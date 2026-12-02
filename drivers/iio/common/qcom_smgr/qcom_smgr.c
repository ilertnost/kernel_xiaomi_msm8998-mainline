// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm Sensor Manager driver
 *
 * Copyright (c) 2021-2025, Yassine Oudjana <y.oudjana@protonmail.com>
 */

#include <linux/iio/buffer.h>
#include <linux/iio/common/qcom_smgr.h>
#include <linux/iio/events.h>
#include <linux/iio/iio.h>
#include <linux/iio/kfifo_buf.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/remoteproc/qcom_rproc.h>
#include <linux/soc/qcom/qmi.h>
#include <linux/soc/qcom/qrtr.h>
#include <linux/types.h>
#include <net/sock.h>

#include "qmi/qmi_sns_smgr.h"

MODULE_IMPORT_NS("QRTR");

#define SMGR_TICKS_PER_SECOND		32768
#define SMGR_REPORT_RATE_HZ		(SMGR_TICKS_PER_SECOND * 2)
#define SMGR_VALUE_DECIMAL_OFFSET	16

/*
 * Several parts are ONE sensor id with TWO data types: the prox/ALS part
 * carries the ambient light as its SECONDARY, and the IMU and barometer carry
 * their die thermometers there. Reports are dispatched by report id, so the
 * second subscription needs an id of its own. Sensor ids are all below 0x80
 * here except the Google 0xf0-0xf9 block, which has no secondary, so setting
 * bit 7 cannot collide.
 */
#define SMGR_SECONDARY_REPORT_ID(id)	((id) | 0x80)

/* scan index of the magnetometer's synthesised heading channel */
#define QCOM_SMGR_MAG_SCAN_ROT		3

static int qcom_smgr_request_all_sensor_info(struct qcom_smgr *smgr,
					     struct qcom_smgr_sensor **sensors)
{
	struct sns_smgr_all_sensor_info_resp resp = {};
	struct qmi_txn txn;
	u8 i;
	int ret;

	dev_dbg(smgr->dev, "Getting available sensors\n");

	ret = qmi_txn_init(&smgr->sns_smgr_hdl, &txn,
			   sns_smgr_all_sensor_info_resp_ei, &resp);
	if (ret < 0) {
		dev_err(smgr->dev, "Failed to initialize QMI TXN: %d\n", ret);
		return ret;
	}

	ret = qmi_send_request(&smgr->sns_smgr_hdl, &smgr->sns_smgr_info, &txn,
			       SNS_SMGR_ALL_SENSOR_INFO_MSG_ID,
			       SNS_SMGR_ALL_SENSOR_INFO_REQ_MAX_LEN, NULL,
			       NULL);
	if (ret) {
		dev_err(smgr->dev,
			"Failed to send available sensors request: %d\n", ret);
		qmi_txn_cancel(&txn);
		return ret;
	}

	ret = qmi_txn_wait(&txn, 5 * HZ);
	if (ret < 0)
		return ret;

	/* Check the response */
	if (resp.result) {
		dev_err(smgr->dev, "Available sensors request failed: 0x%x\n",
			resp.result);
		return -EREMOTEIO;
	}

	*sensors = devm_kzalloc(smgr->dev,
				sizeof(struct qcom_smgr_sensor) * resp.item_len,
				GFP_KERNEL);

	for (i = 0; i < resp.item_len; ++i) {
		(*sensors)[i].id = resp.items[i].id;
		(*sensors)[i].type =
			sns_smgr_sensor_type_from_str(resp.items[i].type);

		/*
		 * Worth keeping: this is how it was established that the SLPI
		 * offers no fused orientation over SMGR, only raw sensors --
		 * which is why the compass is synthesised below.
		 */
		dev_dbg(smgr->dev, "sensor id=0x%02x type='%s' mapped=%d\n",
			 resp.items[i].id, resp.items[i].type,
			 (*sensors)[i].type);

		mutex_init(&(*sensors)[i].lock);
		init_completion(&(*sensors)[i].report);
	}

	return resp.item_len;
}

static int qcom_smgr_request_single_sensor_info(struct qcom_smgr *smgr,
						struct qcom_smgr_sensor *sensor)
{
	struct sns_smgr_single_sensor_info_req req = {
		.sensor_id = sensor->id,
	};
	struct sns_smgr_single_sensor_info_resp resp = {};
	struct qmi_txn txn;
	u8 i;
	int ret;

	dev_vdbg(smgr->dev, "Getting single sensor info for ID 0x%02x\n",
		 sensor->id);

	ret = qmi_txn_init(&smgr->sns_smgr_hdl, &txn,
			   sns_smgr_single_sensor_info_resp_ei, &resp);
	if (ret < 0) {
		dev_err(smgr->dev, "Failed to initialize QMI transaction: %d\n",
			ret);
		return ret;
	}

	ret = qmi_send_request(&smgr->sns_smgr_hdl, &smgr->sns_smgr_info, &txn,
			       SNS_SMGR_SINGLE_SENSOR_INFO_MSG_ID,
			       SNS_SMGR_SINGLE_SENSOR_INFO_REQ_MAX_LEN,
			       sns_smgr_single_sensor_info_req_ei, &req);
	if (ret < 0) {
		dev_err(smgr->dev, "Failed to send sensor data request: %d\n",
			ret);
		qmi_txn_cancel(&txn);
		return ret;
	}

	ret = qmi_txn_wait(&txn, 5 * HZ);
	if (ret < 0)
		return ret;

	/* Check the response */
	if (resp.result) {
		dev_err(smgr->dev, "Single sensor info request failed: 0x%x\n",
			resp.result);
		return -EREMOTEIO;
	}

	sensor->data_type_count = resp.data_type_len;
	sensor->data_types =
		devm_kzalloc(smgr->dev,
			     sizeof(struct qcom_smgr_data_type_item) *
				     sensor->data_type_count,
			     GFP_KERNEL);
	if (!sensor->data_types)
		return -ENOMEM;

	for (i = 0; i < sensor->data_type_count; ++i) {
		sensor->data_types[i].name = devm_kstrdup_const(
			smgr->dev, resp.data_types[i].name, GFP_KERNEL);
		sensor->data_types[i].vendor = devm_kstrdup_const(
			smgr->dev, resp.data_types[i].vendor, GFP_KERNEL);

		sensor->data_types[i].range = resp.data_types[i].range;

		sensor->data_types[i].native_sample_rate_count =
			resp.native_sample_rates[i].rate_count;
		if (sensor->data_types[i].native_sample_rate_count) {
			sensor->data_types[i]
				.native_sample_rates = devm_kmemdup(
				smgr->dev, resp.native_sample_rates[i].rates,
				array_size(sensor->data_types[i]
						   .native_sample_rate_count,
					   sizeof(u16)),
				GFP_KERNEL);
			if (!sensor->data_types[i].native_sample_rates)
				return -ENOMEM;
		}

		sensor->data_types[i].max_sample_rate =
			resp.data_types[i].max_sample_rate_hz;
	}

	return 0;
}

/*
 * Where a sensor's SECONDARY data type lands in its scan, or -1 if it has none
 * worth exposing. A secondary report carries a single value, and it has to be
 * merged into the scan position its channel spec declares rather than the
 * position it arrives in.
 */
static int qcom_smgr_secondary_scan_index(enum qcom_smgr_sensor_type type)
{
	switch (type) {
	case SNS_SMGR_SENSOR_TYPE_PROX_LIGHT:	/* ambient light */
	case SNS_SMGR_SENSOR_TYPE_PRESSURE:	/* BMP280 die temperature */
		return 1;
	/*
	 * Not the LSM6DSM thermometer, even though SMGR advertises it as data
	 * type 1 on both the accelerometer and the gyroscope: subscribing to it
	 * is rejected with result 0x501, while the BMP280's temperature on the
	 * same code path is accepted. The vendor's own sensor list does not
	 * expose it either. Advertising a channel that can never report is
	 * worse than not having one.
	 */
	default:
		return -1;
	}
}

static int qcom_smgr_request_buffering_item(struct qcom_smgr *smgr,
					   struct qcom_smgr_sensor *sensor,
					   u8 data_type, u8 report_id,
					   bool enable)
{
	struct sns_smgr_buffering_req req = {
		.report_id = report_id,
		.notify_suspend_valid = false
	};
	struct sns_smgr_buffering_resp resp = {};
	struct qmi_txn txn;
	u16 sample_rate = 0;
	int ret;

	if (enable) {
		req.action = SNS_SMGR_BUFFERING_ACTION_ADD;

		/*
		 * Report rate and sample rate can be configured separately.
		 * The former is the rate at which buffering report indications
		 * are sent, while the latter is the actual sample rate of the
		 * sensor. If report rate is set lower than sample rate,
		 * multiple samples can be bundled and sent in one report.
		 * A report cannot have 0 samples, therefore report rate cannot
		 * be higher than sample rate.
		 *
		 * Fow now we default to the maximum sample rate and set the
		 * report rate such that every report contains only 1 sample.
		 * This gives us the lowest latency.
		 */
		if (sensor->data_types[data_type].native_sample_rates)
			sample_rate = sensor->data_types[data_type].native_sample_rates
					[sensor->data_types[data_type]
						 .native_sample_rate_count - 1];

		/*
		 * SMGR may support a lower maximum sample rate than natively
		 * supported by the sensor.
		 */
		if (sample_rate == 0 ||
		    sample_rate > sensor->data_types[data_type].max_sample_rate)
			sample_rate = sensor->data_types[data_type].max_sample_rate;

		req.report_rate = sample_rate * SMGR_REPORT_RATE_HZ;

		req.item_len = 1;
		req.items[0].sensor_id = sensor->id;
		req.items[0].data_type = data_type;

		req.items[0].sampling_rate = sample_rate;

		/*
		 * Unknown fields set to values frequently seen in dumps and
		 * known to be working (although many different random values
		 * appear to not cause any trouble).
		 */
		req.items[0].val1 = 3;
		req.items[0].val2 = 1;

	} else
		req.action = SNS_SMGR_BUFFERING_ACTION_DELETE;

	ret = qmi_txn_init(&smgr->sns_smgr_hdl, &txn,
			   sns_smgr_buffering_resp_ei, &resp);
	if (ret < 0) {
		dev_err(smgr->dev, "Failed to initialize QMI TXN: %d\n", ret);
		return ret;
	}

	ret = qmi_send_request(&smgr->sns_smgr_hdl, &smgr->sns_smgr_info, &txn,
			       SNS_SMGR_BUFFERING_MSG_ID,
			       SNS_SMGR_BUFFERING_REQ_MAX_LEN,
			       sns_smgr_buffering_req_ei, &req);
	if (ret < 0) {
		dev_err(smgr->dev, "Failed to send buffering request: %d\n",
			ret);
		qmi_txn_cancel(&txn);
		return ret;
	}

	ret = qmi_txn_wait(&txn, 5 * HZ);
	if (ret < 0)
		return ret;

	/* Check the response */
	if (resp.result) {
		dev_err(smgr->dev, "Buffering request failed: 0x%x\n",
			resp.result);
		return -EREMOTEIO;
	}

	/* Keep track of requested sample rate */
	sensor->data_types[data_type].cur_sample_rate = sample_rate;

	return 0;
}

/*
 * A sensor id can carry a second data type, and it is not decoration. The AMS
 * TMx490x reports 'TMx490x PROX' and 'TMx490x ALS'; the LSM6DSM and the BMP280
 * report their die thermometers the same way. Subscribing to PRIMARY alone was
 * why illuminance had to be scraped out of the PROX report's second value, and
 * that value tracks the proximity IR emitter: covering the sensor drove it
 * from ~124 to ~41088, so covering the phone made the screen BRIGHTER. The ALS
 * data type behaves properly -- 9 lux uncovered, 0 when covered.
 *
 * SMGR will not take both data types as two items of ONE request: it acks the
 * request and then stops reporting that sensor entirely. Two separate
 * requests, each with its own report id, work.
 */
static int qcom_smgr_request_buffering(struct qcom_smgr *smgr,
				       struct qcom_smgr_sensor *sensor,
				       bool enable)
{
	int ret;

	ret = qcom_smgr_request_buffering_item(smgr, sensor,
					       SNS_SMGR_DATA_TYPE_PRIMARY,
					       sensor->id, enable);
	if (ret)
		return ret;

	if (qcom_smgr_secondary_scan_index(sensor->type) < 0 ||
	    sensor->data_type_count <= SNS_SMGR_DATA_TYPE_SECONDARY)
		return 0;

	/*
	 * Deliberately not fatal. SMGR advertises data types it will then
	 * refuse to buffer -- the LSM6DSM thermometer is rejected with 0x501 --
	 * and returning that error here took the whole sensor down with it,
	 * because the caller unwinds and the accelerometer ends up with no
	 * subscription at all. The secondary is always the lesser channel, so
	 * lose it and keep the sensor.
	 */
	ret = qcom_smgr_request_buffering_item(smgr, sensor,
					       SNS_SMGR_DATA_TYPE_SECONDARY,
					       SMGR_SECONDARY_REPORT_ID(sensor->id),
					       enable);
	if (ret)
		dev_warn_ratelimited(smgr->dev,
				     "sensor 0x%02x: no secondary data type: %d\n",
				     sensor->id, ret);

	return 0;
}


/* ---------------------------------------------------------------- compass */

/*
 * A heading has to be synthesised here because nothing else can.
 *
 * The SLPI advertises only raw sensors over SMGR -- ACCEL, GYRO, MAG,
 * PRESSURE, PROX_LIGHT, HALL_EFFECT and a handful of gesture/step ones. The
 * fused orientation the vendor uses lives in SAM, a different QMI service this
 * driver does not speak. And iio-sensor-proxy, which is what every desktop
 * compass consumer talks to, only recognises a compass from a device that
 * exposes in_rot_from_north_magnetic_tilt_comp -- it has no path that fuses a
 * raw magnetometer with an accelerometer itself.
 *
 * So the choice is between doing it here and having no compass at all. This is
 * in-kernel sensor fusion, which upstream IIO would rightly object to; it is
 * here because on this SoC there is no other place to put it.
 *
 * All arithmetic is Q16 fixed point, matching the sample format. No sin/cos is
 * needed: projecting out the vertical component and taking one atan2 does the
 * tilt compensation with dot and cross products alone.
 */

#define SMGR_Q16	(1 << SMGR_VALUE_DECIMAL_OFFSET)
#define SMGR_DEG(x)	((s32)((x) * SMGR_Q16))

/* atan(2^-i) in Q16 degrees */
static const s32 qcom_smgr_cordic_atan[] = {
	2949120, 1740993, 919938, 466945, 234378, 117308, 58666, 29335,
	14667, 7334, 3667, 1834, 917, 458, 229, 115,
};

/*
 * CORDIC in vectoring mode: rotate (x, y) onto the +x axis and accumulate the
 * angle. Returns Q16 degrees in [0, 360). x and y may be any consistent unit --
 * only their ratio matters, so the CORDIC gain is irrelevant.
 */
static s32 qcom_smgr_atan2(s64 y, s64 x)
{
	s64 xn, yn;
	s32 z = 0;
	int i;

	if (!x && !y)
		return 0;

	/* CORDIC only converges for x > 0; fold the other half plane in. */
	if (x < 0) {
		x = -x;
		y = -y;
		z = SMGR_DEG(180);
	}

	for (i = 0; i < ARRAY_SIZE(qcom_smgr_cordic_atan); i++) {
		if (y > 0) {
			xn = x + (y >> i);
			yn = y - (x >> i);
			z += qcom_smgr_cordic_atan[i];
		} else {
			xn = x - (y >> i);
			yn = y + (x >> i);
			z -= qcom_smgr_cordic_atan[i];
		}
		x = xn;
		y = yn;
	}

	/* Fold into [0, 360) */
	while (z < 0)
		z += SMGR_DEG(360);
	while (z >= SMGR_DEG(360))
		z -= SMGR_DEG(360);

	return z;
}

/*
 * qcom_smgr_iio_mount_matrix is what consumers apply to reach the IIO device
 * frame. The heading is computed here rather than by a consumer, so it has to
 * be applied here too -- and it has to be the SAME matrix, or the compass and
 * the screen rotation disagree about which way the phone is pointing.
 *
 * SMGR reports (top, right, into-the-screen), so this is the x/y swap and the
 * z inversion of that matrix, spelled out. Both frames are right-handed and
 * this is a proper rotation, which the cross product below depends on.
 */
static void qcom_smgr_to_iio_frame(const s32 *in, s32 *out)
{
	out[0] = in[1];
	out[1] = in[0];
	out[2] = -in[2];
}

/*
 * Tilt-compensated magnetic heading of the device's +Y axis (the top of the
 * screen), Q16 degrees clockwise from magnetic north.
 *
 * up  = normalised accelerometer vector; at rest it points away from the earth
 * Nh  = m - up (m . up)   -- the horizontal component of the field, i.e. north
 * E   = Nh x up           -- east, and |E| == |Nh| because up is a unit vector
 *                            and perpendicular to Nh, so no normalisation is
 *                            needed before the atan2
 * The device's +Y axis dotted with each of those is simply their y component.
 */
static s32 qcom_smgr_heading(const s32 *accel_smgr, const s32 *mag_smgr)
{
	s32 a[3], m[3], up[3], nh[3];
	s64 norm, dot, ey;
	int i;

	qcom_smgr_to_iio_frame(accel_smgr, a);
	qcom_smgr_to_iio_frame(mag_smgr, m);

	norm = (s64)a[0] * a[0] + (s64)a[1] * a[1] + (s64)a[2] * a[2];
	norm = int_sqrt64(norm);
	if (!norm)
		return 0;

	for (i = 0; i < 3; i++)
		up[i] = div64_s64((s64)a[i] * SMGR_Q16, norm);

	dot = ((s64)m[0] * up[0] + (s64)m[1] * up[1] + (s64)m[2] * up[2])
		>> SMGR_VALUE_DECIMAL_OFFSET;

	for (i = 0; i < 3; i++)
		nh[i] = m[i] - (s32)((dot * up[i]) >> SMGR_VALUE_DECIMAL_OFFSET);

	/* E = Nh x up; only the y component is needed */
	ey = ((s64)nh[2] * up[0] - (s64)nh[0] * up[2])
		>> SMGR_VALUE_DECIMAL_OFFSET;

	return qcom_smgr_atan2(ey, nh[1]);
}

static struct qcom_smgr_sensor *qcom_smgr_find(struct qcom_smgr *smgr,
					       enum qcom_smgr_sensor_type type)
{
	u8 i;

	for (i = 0; i < smgr->sensor_count; i++)
		if (smgr->sensors[i].type == type)
			return &smgr->sensors[i];

	return NULL;
}

/*
 * Two things ask the SLPI to stream a sensor now: the sensor's own IIO buffer,
 * and the magnetometer's compass channel, which needs the accelerometer for
 * tilt. Refcount it, or whichever one stops last silently kills the other.
 * Callers hold sensor->lock.
 */
static int qcom_smgr_buffering_get(struct qcom_smgr *smgr,
				   struct qcom_smgr_sensor *sensor)
{
	int ret;

	if (sensor->buffering_refs++)
		return 0;

	ret = qcom_smgr_request_buffering(smgr, sensor, true);
	if (ret)
		sensor->buffering_refs--;

	return ret;
}

static void qcom_smgr_buffering_put(struct qcom_smgr *smgr,
				    struct qcom_smgr_sensor *sensor)
{
	if (WARN_ON(!sensor->buffering_refs))
		return;

	if (--sensor->buffering_refs)
		return;

	qcom_smgr_request_buffering(smgr, sensor, false);
	sensor->have_report = false;
}

static void qcom_smgr_buffering_report_handler(struct qmi_handle *hdl,
					       struct sockaddr_qrtr *sq,
					       struct qmi_txn *txn,
					       const void *data)
{
	struct qcom_smgr *smgr =
		container_of(hdl, struct qcom_smgr, sns_smgr_hdl);
	const struct sns_smgr_buffering_report_ind *ind = data;
	struct qcom_smgr_sensor *sensor;
	struct qcom_smgr_iio_data iio_data = {};
	bool is_secondary = false;
	int sec, temp;
	u8 i, j;

	for (i = 0; i < smgr->sensor_count; ++i) {
		sensor = &smgr->sensors[i];

		/* Find sensor matching report */
		if (sensor->id == ind->report_id)
			break;

		/*
		 * ...or its second subscription, which carries its own report
		 * id and a single value: the ambient light, or a die
		 * temperature.
		 */
		if (qcom_smgr_secondary_scan_index(sensor->type) >= 0 &&
		    SMGR_SECONDARY_REPORT_ID(sensor->id) == ind->report_id) {
			is_secondary = true;
			break;
		}
	}

	if (i == smgr->sensor_count) {
		dev_warn_ratelimited(smgr->dev,
			"Received buffering report with unknown ID: %02x",
			ind->report_id);
		return;
	}

	/*
	 * Construct data to be passed to IIO. Since we are matching report rate
	 * with sample rate, we only get a single sample in every report.
	 */
	for (j = 0; j < ARRAY_SIZE(ind->samples[0].values); ++j)
		iio_data.values[j] = ind->samples[0].values[j];

	/*
	 * SMGR reports sensor data in 32-bit fixed-point values, with 16 bits
	 * holding the integer part and the other 16 bits holding the numerator
	 * of a fraction with the denominator 2**16.
	 */

	/*
	 * Hard-iron correction. taimen's own magnets bias the field by roughly
	 * three times its magnitude, so without this the heading is meaningless
	 * -- see tools/tk-compass-cal.py.
	 */
	if (sensor->type == SNS_SMGR_SENSOR_TYPE_MAG) {
		s32 mag[3];
		struct qcom_smgr_sensor *accel;

		for (j = 0; j < 3; j++) {
			mag[j] = (s32)le32_to_cpu(iio_data.values[j]) -
				 sensor->calibbias[j];
			iio_data.values[j] = cpu_to_le32(mag[j]);
		}

		accel = qcom_smgr_find(smgr, SNS_SMGR_SENSOR_TYPE_ACCEL);
		if (accel && accel->have_report)
			iio_data.values[3] = cpu_to_le32(
				qcom_smgr_heading((s32 *)accel->last_values,
						  mag));
	}

	/*
	 * Proximity is a boolean (0 or 1, still in the fixed-point format)
	 * meaning "something is within range". Scale it by the sensor range so
	 * there is something to threshold against, and keep the ABI's
	 * polarity: in_proximity_raw is defined so that higher means closer,
	 * and iio-sensor-proxy reports "near" at or above
	 * PROXIMITY_NEAR_LEVEL. Emitting a distance instead is not merely
	 * wrong but unusable -- no threshold reads "far" while uncovered.
	 */
	if (sensor->type == SNS_SMGR_SENSOR_TYPE_PROX_LIGHT && !is_secondary) {
		temp = le32_to_cpu(iio_data.values[0]);
		temp >>= SMGR_VALUE_DECIMAL_OFFSET;
		temp &= 1;
		temp *= sensor->data_types[0].range;
		iio_data.values[0] = cpu_to_le32(temp);
	}

	/*
	 * The hall switch is the same fixed-point boolean, but nothing
	 * thresholds it the way iio-sensor-proxy thresholds proximity, so
	 * report a plain 0 or 1 rather than the Q16.16 1.0 that reads as
	 * 65536. Measured: 65536 with a magnet at the phone's bottom-left
	 * corner, 0 everywhere else.
	 */
	if (sensor->type == SNS_SMGR_SENSOR_TYPE_HALL_EFFECT) {
		temp = le32_to_cpu(iio_data.values[0]);
		temp >>= SMGR_VALUE_DECIMAL_OFFSET;
		iio_data.values[0] = cpu_to_le32(temp & 1);
	}

	/*
	 * Two data types means two subscriptions and two reports, and each
	 * carries only its own values. Merge them through last_values, or
	 * whichever report arrived last would blank the other's channels and a
	 * consumer polling one would read a stale zero in the other.
	 *
	 * A secondary report carries its single value in values[0]; it belongs
	 * at the scan index its channel spec declares.
	 */
	/*
	 * An event-only sensor produces a report exactly when its event fires,
	 * so the report IS the event. It has no scan and nothing to buffer.
	 */
	if (sensor->iio_dev->channels[0].scan_index < 0) {
		const struct iio_chan_spec *chan = &sensor->iio_dev->channels[0];
		u64 code, now;

		if (chan->modified)
			code = IIO_MOD_EVENT_CODE(chan->type, chan->channel,
						  chan->channel2,
						  IIO_EV_TYPE_CHANGE,
						  IIO_EV_DIR_NONE);
		else
			code = IIO_UNMOD_EVENT_CODE(chan->type, chan->channel,
						    IIO_EV_TYPE_CHANGE,
						    IIO_EV_DIR_NONE);

		now = iio_get_time_ns(sensor->iio_dev);

		/*
		 * Coalesce. SMGR does not send one report per detection: a
		 * single step produces a burst of around 25 reports inside 3
		 * ms, bursts arriving roughly 800 ms apart, and every report
		 * carries the same v0=1 with samples_len=1 -- so there is no
		 * edge or count in the payload to tell them apart. Measured:
		 * 270 events for 25 steps.
		 *
		 * ponytail: 100 ms window, which no human gait can beat, so
		 * one burst becomes one event. It is a floor on the duplicates
		 * rather than a fix for them -- the burst cadence is not
		 * understood, and 11 bursts for 25 steps means bursts are not
		 * steps either. Treat in_steps_input on qcom-smgr-step-count
		 * as the accurate source; this event says "moving", not "one
		 * step". The real fix is in the subscription's report rate,
		 * which is set for continuous sensors.
		 */
		if (sensor->last_event_ns &&
		    now - sensor->last_event_ns < 100 * NSEC_PER_MSEC) {
			sensor->have_report = true;
			complete(&sensor->report);
			return;
		}
		sensor->last_event_ns = now;

		iio_push_event(sensor->iio_dev, code, now);

		sensor->have_report = true;
		complete(&sensor->report);
		return;
	}

	sec = qcom_smgr_secondary_scan_index(sensor->type);
	if (sec >= 0) {
		u32 merged[ARRAY_SIZE(iio_data.values)];

		memcpy(merged, sensor->last_values, sizeof(merged));

		if (is_secondary) {
			merged[sec] = le32_to_cpu(iio_data.values[0]);
		} else {
			for (j = 0; j < ARRAY_SIZE(merged); j++)
				if (j != sec)
					merged[j] =
					    le32_to_cpu(iio_data.values[j]);
		}

		for (j = 0; j < ARRAY_SIZE(merged); j++)
			iio_data.values[j] = cpu_to_le32(merged[j]);
	}

	/*
	 * Not iio_push_to_buffers(): the struct is laid out for a 3-axis
	 * sensor, but pressure and prox/light have fewer channels and so a
	 * shorter scan, which puts their timestamp somewhere else entirely.
	 * The _with_timestamp() helper places it per the device's own scan.
	 */
	memcpy(sensor->last_values, iio_data.values,
	       sizeof(sensor->last_values));
	sensor->have_report = true;
	complete(&sensor->report);

	iio_push_to_buffers_with_timestamp(sensor->iio_dev, &iio_data,
					   iio_get_time_ns(sensor->iio_dev));
}

static const struct qmi_msg_handler qcom_smgr_msg_handlers[] = {
	{
		.type = QMI_INDICATION,
		.msg_id = SNS_SMGR_BUFFERING_REPORT_MSG_ID,
		.ei = sns_smgr_buffering_report_ind_ei,
		.decoded_size = sizeof(struct sns_smgr_buffering_report_ind),
		.fn = qcom_smgr_buffering_report_handler,
	},
	{ }
};

static int qcom_smgr_sensor_postenable(struct iio_dev *iio_dev)
{
	struct qcom_smgr *smgr = dev_get_drvdata(iio_dev->dev.parent);
	struct qcom_smgr_iio_priv *priv = iio_priv(iio_dev);
	struct qcom_smgr_sensor *sensor = priv->sensor;
	struct qcom_smgr_sensor *accel;
	int ret;

	mutex_lock(&sensor->lock);
	ret = qcom_smgr_buffering_get(smgr, sensor);
	mutex_unlock(&sensor->lock);
	if (ret)
		return ret;

	/*
	 * The heading needs gravity, and the accelerometer is a separate SMGR
	 * sensor with its own stream -- so scanning the compass has to start it
	 * too, or every report would be computed against a stale sample.
	 */
	if (!test_bit(QCOM_SMGR_MAG_SCAN_ROT, iio_dev->active_scan_mask))
		return 0;

	accel = qcom_smgr_find(smgr, SNS_SMGR_SENSOR_TYPE_ACCEL);
	if (!accel)
		return 0;

	mutex_lock(&accel->lock);
	ret = qcom_smgr_buffering_get(smgr, accel);
	mutex_unlock(&accel->lock);
	if (ret) {
		mutex_lock(&sensor->lock);
		qcom_smgr_buffering_put(smgr, sensor);
		mutex_unlock(&sensor->lock);
		return ret;
	}

	priv->tilt_ref = true;

	return 0;
}

static int qcom_smgr_sensor_predisable(struct iio_dev *iio_dev)
{
	struct qcom_smgr *smgr = dev_get_drvdata(iio_dev->dev.parent);
	struct qcom_smgr_iio_priv *priv = iio_priv(iio_dev);
	struct qcom_smgr_sensor *sensor = priv->sensor;
	struct qcom_smgr_sensor *accel;

	if (priv->tilt_ref) {
		accel = qcom_smgr_find(smgr, SNS_SMGR_SENSOR_TYPE_ACCEL);
		if (accel) {
			mutex_lock(&accel->lock);
			qcom_smgr_buffering_put(smgr, accel);
			mutex_unlock(&accel->lock);
		}
		priv->tilt_ref = false;
	}

	mutex_lock(&sensor->lock);
	qcom_smgr_buffering_put(smgr, sensor);
	mutex_unlock(&sensor->lock);

	return 0;
}

static const struct iio_buffer_setup_ops qcom_smgr_buffer_ops = {
	.postenable = &qcom_smgr_sensor_postenable,
	.predisable = &qcom_smgr_sensor_predisable
};

/*
 * MEASURED with tools/tk-mount-cal.py, which names each pose by the edge that
 * points at the CEILING and checks its own answer against a fourth pose.
 *
 * An accelerometer at rest reads +1 g along whatever axis points up, so each
 * pose simply *is* that device axis expressed in SMGR's frame:
 *
 *   screen at the ceiling      SMGR (+0.16, +0.04, -9.82)  =>  smgr -z is device +z
 *   top edge at the ceiling    SMGR (+9.95, -0.62, +0.43)  =>  smgr +x is device +y
 *   top edge to your right     SMGR (-0.39, -9.85, +0.23)  =>  smgr +y is device +x
 *   top edge to your left      SMGR (-0.40, +9.87, +0.40)  =>  agrees, opposite sign
 *
 * So SMGR reports (top, right, into-the-screen). x and y are swapped relative
 * to the device frame and z is inverted, which is a proper rotation with
 * determinant +1.
 *
 * An earlier comment here recorded (right, top, into-the-screen) and insisted
 * the determinant had to be -1. That measurement was wrong. It came from a
 * tool that assigned poses by the order it happened to see the phone go still,
 * so one missed or extra steady moment shifted every pose by one -- and it
 * expected the wrong sign for its own third pose, so both matrices it scored
 * failed that pose and the mismatch was read as noise. The result on the
 * device was a phone iio-sensor-proxy called "normal" while it was physically
 * in landscape: a 90 degree error, in the direction that comment warned about.
 *
 * A reflection would have been suspicious on its own -- a physical mounting
 * cannot produce one.
 */
static const struct iio_mount_matrix qcom_smgr_iio_mount_matrix = {
	.rotation = {
		"0", "1", "0",
		"1", "0", "0",
		"0", "0", "-1"
	}
};

static const struct iio_mount_matrix *
qcom_smgr_iio_get_mount_matrix(const struct iio_dev *iio_dev,
			       const struct iio_chan_spec *chan)
{
	return &qcom_smgr_iio_mount_matrix;
}

static const struct iio_chan_spec_ext_info qcom_smgr_iio_ext_info[] = {
	IIO_MOUNT_MATRIX(IIO_SHARED_BY_DIR, qcom_smgr_iio_get_mount_matrix),
	{ }
};

/*
 * SMGR only pushes, so a raw read has to either piggy-back on a buffer that
 * is already streaming or briefly subscribe on its own. Enabling buffering
 * always produces one report immediately, including for the prox/light part,
 * which otherwise only reports on change.
 */
static int qcom_smgr_read_one(struct iio_dev *iio_dev,
			      struct iio_chan_spec const *chan, int *val)
{
	struct qcom_smgr *smgr = dev_get_drvdata(iio_dev->dev.parent);
	struct qcom_smgr_iio_priv *priv = iio_priv(iio_dev);
	struct qcom_smgr_sensor *sensor = priv->sensor;
	int ret = 0;

	mutex_lock(&sensor->lock);

	/*
	 * Refcounted, so this no longer has to special-case "already
	 * streaming": it either starts the stream or joins one, and only the
	 * last user stops it. Previously a raw read taken while something else
	 * was streaming returned -EAGAIN until the first report arrived, and a
	 * raw read taken while the compass held the accelerometer would have
	 * torn that stream down on the way out.
	 */
	reinit_completion(&sensor->report);

	ret = qcom_smgr_buffering_get(smgr, sensor);
	if (ret)
		goto out;

	if (!wait_for_completion_timeout(&sensor->report, HZ))
		ret = -ETIMEDOUT;

	qcom_smgr_buffering_put(smgr, sensor);

	if (ret)
		goto out;

	*val = sensor->last_values[chan->scan_index];

out:
	mutex_unlock(&sensor->lock);

	return ret ? ret : IIO_VAL_INT;
}

static int qcom_smgr_iio_read_raw(struct iio_dev *iio_dev,
				  struct iio_chan_spec const *chan, int *val,
				  int *val2, long mask)
{
	struct qcom_smgr_iio_priv *priv = iio_priv(iio_dev);

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
	case IIO_CHAN_INFO_PROCESSED:
		return qcom_smgr_read_one(iio_dev, chan, val);
	case IIO_CHAN_INFO_SAMP_FREQ:
		*val = priv->sensor->data_types[0].cur_sample_rate;
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_CALIBBIAS:
		*val = priv->sensor->calibbias[chan->scan_index];
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		if (chan->type == IIO_PRESSURE) {
			/* SMGR reports hPa; IIO wants kPa */
			*val = 1;
			*val2 = (1 << SMGR_VALUE_DECIMAL_OFFSET) * 10;
			return IIO_VAL_FRACTIONAL;
		}

		if (chan->type == IIO_TEMP) {
			/* Q16.16 degrees C; IIO wants millidegrees */
			*val = 1000;
			*val2 = 1 << SMGR_VALUE_DECIMAL_OFFSET;
			return IIO_VAL_FRACTIONAL;
		}

		*val = 1;
		*val2 = 1 << SMGR_VALUE_DECIMAL_OFFSET;
		return IIO_VAL_FRACTIONAL;
	default:
		return -EINVAL;
	}
}

static int qcom_smgr_iio_write_raw(struct iio_dev *iio_dev,
				   struct iio_chan_spec const *chan, int val,
				   int val2, long mask)
{
	struct qcom_smgr_iio_priv *priv = iio_priv(iio_dev);

	switch (mask) {
	case IIO_CHAN_INFO_SAMP_FREQ:
		if (!iio_device_claim_direct(iio_dev))
			return -EBUSY;

		priv->sensor->data_types[0].cur_sample_rate = val;

		iio_device_release_direct(iio_dev);
		return 0;
	case IIO_CHAN_INFO_CALIBBIAS:
		priv->sensor->calibbias[chan->scan_index] = val;
		return 0;
	default:
		return -EINVAL;
	}
}

static int qcom_smgr_iio_read_avail(struct iio_dev *iio_dev,
				    struct iio_chan_spec const *chan,
				    const int **vals, int *type, int *length,
				    long mask)
{
	struct qcom_smgr_iio_priv *priv = iio_priv(iio_dev);

	switch (mask) {
	case IIO_CHAN_INFO_SAMP_FREQ:
		*type = IIO_VAL_INT;
		*vals = priv->samp_freq_vals;
		*length = ARRAY_SIZE(priv->samp_freq_vals);
		return IIO_AVAIL_RANGE;
	default:
		return -EINVAL;
	}
}

static int qcom_smgr_iio_read_event_config(struct iio_dev *iio_dev,
					   const struct iio_chan_spec *chan,
					   enum iio_event_type type,
					   enum iio_event_direction dir)
{
	struct qcom_smgr_iio_priv *priv = iio_priv(iio_dev);

	return priv->event_enabled;
}

/*
 * Enabling the event is what subscribes. An event-only sensor has no buffer to
 * turn on, so this is the only path that can start it, and the refcount is
 * shared with buffered users so the two cannot tread on each other.
 */
static int qcom_smgr_iio_write_event_config(struct iio_dev *iio_dev,
					    const struct iio_chan_spec *chan,
					    enum iio_event_type type,
					    enum iio_event_direction dir,
					    bool state)
{
	struct qcom_smgr *smgr = dev_get_drvdata(iio_dev->dev.parent);
	struct qcom_smgr_iio_priv *priv = iio_priv(iio_dev);
	struct qcom_smgr_sensor *sensor = priv->sensor;
	int ret = 0;

	mutex_lock(&sensor->lock);

	if (state == priv->event_enabled)
		goto out;

	if (state) {
		ret = qcom_smgr_buffering_get(smgr, sensor);
		if (ret)
			goto out;
	} else {
		qcom_smgr_buffering_put(smgr, sensor);
	}

	priv->event_enabled = state;
out:
	mutex_unlock(&sensor->lock);

	return ret;
}

static const struct iio_info qcom_smgr_iio_info = {
	.read_raw = qcom_smgr_iio_read_raw,
	.write_raw = qcom_smgr_iio_write_raw,
	.read_avail = qcom_smgr_iio_read_avail,
	.read_event_config = qcom_smgr_iio_read_event_config,
	.write_event_config = qcom_smgr_iio_write_event_config,
};

static const struct iio_chan_spec qcom_smgr_accel_iio_channels[] = {
	{
		.type = IIO_ACCEL,
		.modified = true,
		.channel2 = IIO_MOD_X,
		.scan_index = 0,
		.scan_type = {
			.sign = 's',
			.realbits = 32,
			.storagebits = 32,
			.endianness = IIO_LE,
		},
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE) |
					    BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = qcom_smgr_iio_ext_info
	},
	{
		.type = IIO_ACCEL,
		.modified = true,
		.channel2 = IIO_MOD_Y,
		.scan_index = 1,
		.scan_type = {
			.sign = 's',
			.realbits = 32,
			.storagebits = 32,
			.endianness = IIO_LE,
		},
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE) |
					    BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = qcom_smgr_iio_ext_info
	},
	{
		.type = IIO_ACCEL,
		.modified = true,
		.channel2 = IIO_MOD_Z,
		.scan_index = 2,
		.scan_type = {
			.sign = 's',
			.realbits = 32,
			.storagebits = 32,
			.endianness = IIO_LE,
		},
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE) |
					    BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = qcom_smgr_iio_ext_info
	},
	{
		.type = IIO_TIMESTAMP,
		.channel = -1,
		.scan_index = 3,
		.scan_type = {
			.sign = 's',
			.realbits = 64,
			.storagebits = 64,
			.endianness = IIO_LE,
		},
	}
};

static const struct iio_chan_spec qcom_smgr_gyro_iio_channels[] = {
	{
		.type = IIO_ANGL_VEL,
		.modified = true,
		.channel2 = IIO_MOD_X,
		.scan_index = 0,
		.scan_type = {
			.sign = 's',
			.realbits = 32,
			.storagebits = 32,
			.endianness = IIO_LE,
		},
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE) |
					    BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = qcom_smgr_iio_ext_info
	},
	{
		.type = IIO_ANGL_VEL,
		.modified = true,
		.channel2 = IIO_MOD_Y,
		.scan_index = 1,
		.scan_type = {
			.sign = 's',
			.realbits = 32,
			.storagebits = 32,
			.endianness = IIO_LE,
		},
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE) |
					    BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = qcom_smgr_iio_ext_info
	},
	{
		.type = IIO_ANGL_VEL,
		.modified = true,
		.channel2 = IIO_MOD_Z,
		.scan_index = 2,
		.scan_type = {
			.sign = 's',
			.realbits = 32,
			.storagebits = 32,
			.endianness = IIO_LE,
		},
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE) |
					    BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = qcom_smgr_iio_ext_info
	},
	{
		.type = IIO_TIMESTAMP,
		.channel = -1,
		.scan_index = 3,
		.scan_type = {
			.sign = 's',
			.realbits = 64,
			.storagebits = 64,
			.endianness = IIO_LE,
		},
	}
};

static const struct iio_chan_spec qcom_smgr_mag_iio_channels[] = {
	{
		.type = IIO_MAGN,
		.modified = true,
		.channel2 = IIO_MOD_X,
		.scan_index = 0,
		.scan_type = {
			.sign = 's',
			.realbits = 32,
			.storagebits = 32,
			.endianness = IIO_LE,
		},
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
				      BIT(IIO_CHAN_INFO_CALIBBIAS),
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE) |
					    BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = qcom_smgr_iio_ext_info
	},
	{
		.type = IIO_MAGN,
		.modified = true,
		.channel2 = IIO_MOD_Y,
		.scan_index = 1,
		.scan_type = {
			.sign = 's',
			.realbits = 32,
			.storagebits = 32,
			.endianness = IIO_LE,
		},
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
				      BIT(IIO_CHAN_INFO_CALIBBIAS),
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE) |
					    BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = qcom_smgr_iio_ext_info
	},
	{
		.type = IIO_MAGN,
		.modified = true,
		.channel2 = IIO_MOD_Z,
		.scan_index = 2,
		.scan_type = {
			.sign = 's',
			.realbits = 32,
			.storagebits = 32,
			.endianness = IIO_LE,
		},
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
				      BIT(IIO_CHAN_INFO_CALIBBIAS),
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE) |
					    BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = qcom_smgr_iio_ext_info
	},
	{
		/*
		 * The synthesised heading -- see the compass block above. This
		 * exact channel is what iio-sensor-proxy matches on to decide a
		 * device has a compass at all (its udev rule tests
		 * scan_elements/in_rot_from_north_magnetic_tilt_comp_en), so
		 * the type and modifier are not free choices.
		 *
		 * No mount matrix: a heading is already in the frame the
		 * consumer wants, and rotating it would be meaningless.
		 */
		.type = IIO_ROT,
		.modified = true,
		.channel2 = IIO_MOD_NORTH_MAGN_TILT_COMP,
		.scan_index = QCOM_SMGR_MAG_SCAN_ROT,
		.scan_type = {
			.sign = 's',
			.realbits = 32,
			.storagebits = 32,
			.endianness = IIO_LE,
		},
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
				      BIT(IIO_CHAN_INFO_SCALE),
	},
	{
		.type = IIO_TIMESTAMP,
		.channel = -1,
		.scan_index = 4,
		.scan_type = {
			.sign = 's',
			.realbits = 64,
			.storagebits = 64,
			.endianness = IIO_LE,
		},
	}
};

static const struct iio_chan_spec qcom_smgr_prox_iio_channels[] = {
	{
		.type = IIO_PROXIMITY,
		.scan_index = 0,
		.scan_type = {
			.sign = 'u',
			.realbits = 32,
			.storagebits = 32,
			.endianness = IIO_LE,
		},
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
				      BIT(IIO_CHAN_INFO_SCALE) |
				      BIT(IIO_CHAN_INFO_SAMP_FREQ)
	},
	{
		/*
		 * The SECONDARY data type carries the real ambient-light
		 * channel; it is subscribed with its own report id (see the
		 * SECONDARY handling above). An older comment here claimed
		 * that subscribing to it made SMGR stop reporting altogether
		 * -- that was wrong, and acting on it regresses lux back to
		 * the IR-crosstalk channel. Do not "restore" it.
		 */
		.type = IIO_LIGHT,
		.scan_index = 1,
		.scan_type = {
			.sign = 'u',
			.realbits = 32,
			.storagebits = 32,
			.endianness = IIO_LE,
		},
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
				      BIT(IIO_CHAN_INFO_SCALE) |
				      BIT(IIO_CHAN_INFO_SAMP_FREQ)
	},
	{
		.type = IIO_TIMESTAMP,
		.channel = -1,
		.scan_index = 3,
		.scan_type = {
			.sign = 's',
			.realbits = 64,
			.storagebits = 64,
			.endianness = IIO_LE,
		},
	},
};

static const struct iio_chan_spec qcom_smgr_pressure_iio_channels[] = {
	{
		.type = IIO_PRESSURE,
		.scan_index = 0,
		.scan_type = {
			.sign = 'u',
			.realbits = 32,
			.storagebits = 32,
			.endianness = IIO_LE,
		},
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
				      BIT(IIO_CHAN_INFO_SCALE) |
				      BIT(IIO_CHAN_INFO_SAMP_FREQ)
	},
	{
		/*
		 * The BMP280's own die temperature, its SECONDARY data type.
		 * Not a room thermometer: it reads the barometer's silicon,
		 * which sits above ambient by however hard the phone is
		 * working. It is what the part offers, and IIO_TEMP is what
		 * that is.
		 */
		.type = IIO_TEMP,
		.scan_index = 1,
		.scan_type = {
			.sign = 's',
			.realbits = 32,
			.storagebits = 32,
			.endianness = IIO_LE,
		},
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
				      BIT(IIO_CHAN_INFO_SCALE),
	},
	{
		.type = IIO_TIMESTAMP,
		.channel = -1,
		.scan_index = 3,
		.scan_type = {
			.sign = 's',
			.realbits = 64,
			.storagebits = 64,
			.endianness = IIO_LE,
		},
	}
};

/*
 * IIO_INDEX for the sensors IIO has no type for. It carries no unit claim,
 * which is the point: a hall switch is not a proximity sensor and a strain
 * gauge is not a pressure, and typing them as either would have consumers --
 * iio-sensor-proxy above all -- pick them up as something they are not.
 */
#define QCOM_SMGR_INDEX_CHANNEL(idx)					\
	{								\
		.type = IIO_INDEX,					\
		.indexed = 1,						\
		.channel = (idx),					\
		.scan_index = (idx),					\
		.scan_type = {						\
			.sign = 'u',					\
			.realbits = 32,					\
			.storagebits = 32,				\
			.endianness = IIO_LE,				\
		},							\
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW)		\
	}

#define QCOM_SMGR_TIMESTAMP_CHANNEL(idx)				\
	{								\
		.type = IIO_TIMESTAMP,					\
		.channel = -1,						\
		.scan_index = (idx),					\
		.scan_type = {						\
			.sign = 's',					\
			.realbits = 64,					\
			.storagebits = 64,				\
			.endianness = IIO_LE,				\
		},							\
	}

/*
 * The AK8789 hall switch: a boolean, 0 clear and the sensor range when a
 * magnet is close, the same shape as proximity. It reports on subscribe, so a
 * raw read answers immediately.
 *
 * Not IIO_PROXIMITY, deliberately. iio-sensor-proxy publishes the first
 * proximity device it finds, and this one has no PROXIMITY_NEAR_LEVEL, so
 * offering it as one risks it shadowing the real prox/ALS part and taking
 * call blanking with it.
 */
static const struct iio_chan_spec qcom_smgr_hall_iio_channels[] = {
	QCOM_SMGR_INDEX_CHANNEL(0),
	QCOM_SMGR_TIMESTAMP_CHANNEL(3)
};

/*
 * Elmyra, the squeeze sensor along the lower edges. Three values per report,
 * measured: squeezing moves the first by roughly 4600 counts on a ~67062400
 * offset, which is a strain gauge bridge with a large DC bias, not a scaled
 * quantity. What the three are individually is NOT established -- plausibly
 * two gauges and something fused, but that is a guess -- so they are exposed
 * raw and unnamed rather than given units this driver cannot justify.
 *
 * Squeeze detection is a threshold, and a threshold is policy: it belongs in
 * userspace, which can also calibrate out the bias.
 */
static const struct iio_chan_spec qcom_smgr_elmyra_iio_channels[] = {
	QCOM_SMGR_INDEX_CHANNEL(0),
	QCOM_SMGR_INDEX_CHANNEL(1),
	QCOM_SMGR_INDEX_CHANNEL(2),
	QCOM_SMGR_TIMESTAMP_CHANNEL(3)
};

/*
 * The LSM6DSM step counter. IIO_CHAN_INFO_PROCESSED, so in_steps_input: the
 * count arrives as a plain integer, NOT in the Q16.16 everything else here
 * uses. Measured -- it read 25 after a 25 step walk, where fixed point would
 * have read 1638400.
 */
static const struct iio_chan_spec qcom_smgr_step_count_iio_channels[] = {
	{
		.type = IIO_STEPS,
		.scan_index = 0,
		.scan_type = {
			.sign = 'u',
			.realbits = 32,
			.storagebits = 32,
			.endianness = IIO_LE,
		},
		.info_mask_separate = BIT(IIO_CHAN_INFO_PROCESSED)
	},
	QCOM_SMGR_TIMESTAMP_CHANNEL(3)
};

/*
 * Step detection, activity, inactivity and the three FTM4 wake gestures report
 * ONLY when the event fires -- measured: a raw read of any of them blocks
 * until the subscription times out, because no report is produced on subscribe
 * the way every other sensor here does one. There is no level to sample, so
 * they carry no IIO_CHAN_INFO_RAW and are exposed as IIO events instead.
 *
 * IIO_EV_TYPE_CHANGE, not INSTANCE: this kernel's uapi has no
 * IIO_EV_TYPE_INSTANCE, which would otherwise be the closer fit for a
 * momentary detection.
 *
 * Enabling the event is what starts the subscription -- these devices have no
 * buffer worth enabling, so without that hook nothing would ever ask SMGR for
 * the sensor and no event could arrive.
 */
static const struct iio_event_spec qcom_smgr_change_event = {
	.type = IIO_EV_TYPE_CHANGE,
	.dir = IIO_EV_DIR_NONE,
	.mask_separate = BIT(IIO_EV_INFO_ENABLE),
};

#define QCOM_SMGR_EVENT_CHANNELS(name, chan_type, ...)			\
	static const struct iio_chan_spec name[] = {			\
		{							\
			.type = (chan_type),				\
			__VA_ARGS__					\
			.scan_index = -1,				\
			.event_spec = &qcom_smgr_change_event,		\
			.num_event_specs = 1,				\
		}							\
	}

/* A step was taken. */
QCOM_SMGR_EVENT_CHANNELS(qcom_smgr_step_detect_iio_channels, IIO_STEPS);

/*
 * The LSM6DSM's motion and no-motion interrupts. Inactivity is genuinely
 * "still"; activity is "something moved" with no finer claim than that, so it
 * gets an unmodified IIO_ACTIVITY channel rather than a walking or running
 * modifier it has not earned.
 */
QCOM_SMGR_EVENT_CHANNELS(qcom_smgr_activity_iio_channels, IIO_ACTIVITY);
QCOM_SMGR_EVENT_CHANNELS(qcom_smgr_inactivity_iio_channels, IIO_ACTIVITY,
			 .modified = 1, .channel2 = IIO_MOD_STILL,);

/*
 * The wake gestures. IIO has no gesture type and inventing one out of
 * IIO_PROXIMITY or IIO_ACTIVITY would claim a meaning these do not have, so
 * they are IIO_INDEX: the device name says which gesture, and the event says
 * it happened. If something ever needs to act on these the idiomatic form is
 * an input device emitting KEY_WAKEUP, which is a userspace-visible policy
 * choice rather than a driver one.
 */
QCOM_SMGR_EVENT_CHANNELS(qcom_smgr_gesture_iio_channels, IIO_INDEX,
			 .indexed = 1, .channel = 0,);

static const char *const qcom_smgr_sensor_type_device_names[] = {
	[SNS_SMGR_SENSOR_TYPE_ACCEL] = "qcom-smgr-accel",
	[SNS_SMGR_SENSOR_TYPE_GYRO] = "qcom-smgr-gyro",
	[SNS_SMGR_SENSOR_TYPE_MAG] = "qcom-smgr-mag",
	[SNS_SMGR_SENSOR_TYPE_PROX_LIGHT] = "qcom-smgr-prox-light",
	[SNS_SMGR_SENSOR_TYPE_PRESSURE] = "qcom-smgr-pressure",
	[SNS_SMGR_SENSOR_TYPE_HALL_EFFECT] = "qcom-smgr-hall-effect",
	[SNS_SMGR_SENSOR_TYPE_STEP_DETECTOR] = "qcom-smgr-step-detector",
	[SNS_SMGR_SENSOR_TYPE_STEP_COUNT] = "qcom-smgr-step-count",
	[SNS_SMGR_SENSOR_TYPE_ACTIVITY] = "qcom-smgr-activity",
	[SNS_SMGR_SENSOR_TYPE_INACTIVITY] = "qcom-smgr-inactivity",
	[SNS_SMGR_SENSOR_TYPE_ELMYRA] = "qcom-smgr-elmyra",
	[SNS_SMGR_SENSOR_TYPE_DOUBLE_TAP] = "qcom-smgr-double-tap",
	[SNS_SMGR_SENSOR_TYPE_LONG_PRESS] = "qcom-smgr-long-press",
	[SNS_SMGR_SENSOR_TYPE_SWIPE_UP] = "qcom-smgr-swipe-up"
};

static const struct iio_chan_spec *const qcom_smgr_sensor_type_iio_channels[] = {
	[SNS_SMGR_SENSOR_TYPE_ACCEL] = qcom_smgr_accel_iio_channels,
	[SNS_SMGR_SENSOR_TYPE_GYRO] = qcom_smgr_gyro_iio_channels,
	[SNS_SMGR_SENSOR_TYPE_MAG] = qcom_smgr_mag_iio_channels,
	[SNS_SMGR_SENSOR_TYPE_PROX_LIGHT] = qcom_smgr_prox_iio_channels,
	[SNS_SMGR_SENSOR_TYPE_PRESSURE] = qcom_smgr_pressure_iio_channels,
	[SNS_SMGR_SENSOR_TYPE_HALL_EFFECT] = qcom_smgr_hall_iio_channels,
	[SNS_SMGR_SENSOR_TYPE_STEP_DETECTOR] = qcom_smgr_step_detect_iio_channels,
	[SNS_SMGR_SENSOR_TYPE_STEP_COUNT] = qcom_smgr_step_count_iio_channels,
	[SNS_SMGR_SENSOR_TYPE_ACTIVITY] = qcom_smgr_activity_iio_channels,
	[SNS_SMGR_SENSOR_TYPE_INACTIVITY] = qcom_smgr_inactivity_iio_channels,
	[SNS_SMGR_SENSOR_TYPE_ELMYRA] = qcom_smgr_elmyra_iio_channels,
	[SNS_SMGR_SENSOR_TYPE_DOUBLE_TAP] = qcom_smgr_gesture_iio_channels,
	[SNS_SMGR_SENSOR_TYPE_LONG_PRESS] = qcom_smgr_gesture_iio_channels,
	[SNS_SMGR_SENSOR_TYPE_SWIPE_UP] = qcom_smgr_gesture_iio_channels
};

static const size_t qcom_smgr_sensor_type_num_channels[] = {
	[SNS_SMGR_SENSOR_TYPE_ACCEL] = ARRAY_SIZE(qcom_smgr_accel_iio_channels),
	[SNS_SMGR_SENSOR_TYPE_GYRO] = ARRAY_SIZE(qcom_smgr_gyro_iio_channels),
	[SNS_SMGR_SENSOR_TYPE_MAG] = ARRAY_SIZE(qcom_smgr_mag_iio_channels),
	[SNS_SMGR_SENSOR_TYPE_PROX_LIGHT] = ARRAY_SIZE(qcom_smgr_prox_iio_channels),
	[SNS_SMGR_SENSOR_TYPE_PRESSURE] = ARRAY_SIZE(qcom_smgr_pressure_iio_channels),
	[SNS_SMGR_SENSOR_TYPE_HALL_EFFECT] = ARRAY_SIZE(qcom_smgr_hall_iio_channels),
	[SNS_SMGR_SENSOR_TYPE_STEP_DETECTOR] = ARRAY_SIZE(qcom_smgr_step_detect_iio_channels),
	[SNS_SMGR_SENSOR_TYPE_STEP_COUNT] = ARRAY_SIZE(qcom_smgr_step_count_iio_channels),
	[SNS_SMGR_SENSOR_TYPE_ACTIVITY] = ARRAY_SIZE(qcom_smgr_activity_iio_channels),
	[SNS_SMGR_SENSOR_TYPE_INACTIVITY] = ARRAY_SIZE(qcom_smgr_inactivity_iio_channels),
	[SNS_SMGR_SENSOR_TYPE_ELMYRA] = ARRAY_SIZE(qcom_smgr_elmyra_iio_channels),
	[SNS_SMGR_SENSOR_TYPE_DOUBLE_TAP] = ARRAY_SIZE(qcom_smgr_gesture_iio_channels),
	[SNS_SMGR_SENSOR_TYPE_LONG_PRESS] = ARRAY_SIZE(qcom_smgr_gesture_iio_channels),
	[SNS_SMGR_SENSOR_TYPE_SWIPE_UP] = ARRAY_SIZE(qcom_smgr_gesture_iio_channels)
};

static int qcom_smgr_register_sensor(struct qcom_smgr *smgr,
				     struct qcom_smgr_sensor *sensor)
{
	struct iio_dev *iio_dev;
	struct qcom_smgr_iio_priv *priv;
	int ret;

	iio_dev = devm_iio_device_alloc(smgr->dev, sizeof(*priv));
	if (!iio_dev)
		return -ENOMEM;

	priv = iio_priv(iio_dev);
	priv->sensor = sensor;

	priv->samp_freq_vals[0] = 1;
	priv->samp_freq_vals[1] = 1;
	priv->samp_freq_vals[2] = priv->sensor->data_types[0].max_sample_rate;

	iio_dev->name = qcom_smgr_sensor_type_device_names[sensor->type];
	iio_dev->info = &qcom_smgr_iio_info;
	iio_dev->channels = qcom_smgr_sensor_type_iio_channels[sensor->type];
	iio_dev->num_channels = qcom_smgr_sensor_type_num_channels[sensor->type];

	sensor->iio_dev = iio_dev;

	ret = devm_iio_kfifo_buffer_setup(smgr->dev, iio_dev,
					  &qcom_smgr_buffer_ops);
	if (ret) {
		dev_err(smgr->dev, "Failed to setup buffer: %pe\n",
			ERR_PTR(ret));
		return ret;
	}

	ret = devm_iio_device_register(smgr->dev, iio_dev);
	if (ret) {
		dev_err(smgr->dev, "Failed to register IIO device: %pe\n",
			ERR_PTR(ret));
		return ret;
	}

	return 0;
}

static int qcom_smgr_probe(struct qrtr_device *qdev)
{
	struct qcom_smgr *smgr;
	int i, j;
	int ret;

	smgr = devm_kzalloc(&qdev->dev, sizeof(*smgr), GFP_KERNEL);
	if (!smgr)
		return -ENOMEM;

	smgr->dev = &qdev->dev;

	smgr->sns_smgr_info.sq_family = AF_QIPCRTR;
	smgr->sns_smgr_info.sq_node = qdev->node;
	smgr->sns_smgr_info.sq_port = qdev->port;

	dev_set_drvdata(&qdev->dev, smgr);

	ret = qmi_handle_init(&smgr->sns_smgr_hdl,
			      SNS_SMGR_SINGLE_SENSOR_INFO_RESP_MAX_LEN, NULL,
			      qcom_smgr_msg_handlers);
	if (ret < 0)
		return dev_err_probe(smgr->dev, ret,
			"Failed to initialize sensor manager handle\n");

	ret = devm_add_action_or_reset(smgr->dev,
				       (void(*)(void *))qmi_handle_release,
				       &smgr->sns_smgr_hdl);
	if (ret)
		return ret;

	ret = qcom_smgr_request_all_sensor_info(smgr, &smgr->sensors);
	if (ret < 0)
		return dev_err_probe(smgr->dev, ret,
			"Failed to get available sensors\n");

	smgr->sensor_count = ret;

	/* Get primary and secondary sensors from each sensor ID */
	for (i = 0; i < smgr->sensor_count; i++) {
		ret = qcom_smgr_request_single_sensor_info(smgr,
							   &smgr->sensors[i]);
		if (ret < 0)
			return dev_err_probe(smgr->dev, ret,
				"Failed to get sensors from ID 0x%02x\n",
				smgr->sensors[i].id);

		for (j = 0; j < smgr->sensors[i].data_type_count; j++) {
			/* Default to maximum sample rate */
			smgr->sensors[i].data_types->cur_sample_rate =
				smgr->sensors[i].data_types->max_sample_rate;

			/*
			 * Worth keeping the range and rate: this is how the
			 * prox/ALS ordering was confirmed against the vendor's
			 * own naming rather than assumed.
			 */
			dev_dbg(smgr->dev,
				"0x%02x,%d: vendor='%s' name='%s' range=%u max_rate=%u\n",
				smgr->sensors[i].id, j,
				smgr->sensors[i].data_types[j].vendor,
				smgr->sensors[i].data_types[j].name,
				smgr->sensors[i].data_types[j].range,
				smgr->sensors[i].data_types[j].max_sample_rate);
		}

		/* Skip if sensor type is not supported */
		if (smgr->sensors[i].type == SNS_SMGR_SENSOR_TYPE_UNKNOWN ||
		    !qcom_smgr_sensor_type_iio_channels[smgr->sensors[i].type])
			continue;

		ret = qcom_smgr_register_sensor(smgr, &smgr->sensors[i]);
		if (ret)
			return dev_err_probe(smgr->dev, ret,
				"Failed to register sensor 0x%02x\n",
				smgr->sensors[i].id);
	}

	return 0;
}

static const struct qrtr_device_id qcom_smgr_qrtr_match[] = {
	{
		.service = SNS_SMGR_QMI_SVC_ID,
		/* Found on MSM8953 */
		.instance = QRTR_INSTANCE_CONST(0, 1)
	},
	{
		.service = SNS_SMGR_QMI_SVC_ID,
		/* Found on MSM8974 and MSM8226 */
		.instance = QRTR_INSTANCE_CONST(1, 0)
	},
	{
		.service = SNS_SMGR_QMI_SVC_ID,
		/* Found on MSM8996 and SDM660 */
		.instance = QRTR_INSTANCE_CONST(1, 50)
	},
	{ },
};
MODULE_DEVICE_TABLE(qrtr, qcom_smgr_qrtr_match);

static struct qrtr_driver qcom_smgr_driver = {
	.probe = qcom_smgr_probe,
	.id_table = qcom_smgr_qrtr_match,
	.driver	= {
		.name = "qcom_smgr",
	},
};
module_qrtr_driver(qcom_smgr_driver);

MODULE_AUTHOR("Yassine Oudjana <y.oudjana@protonmail.com>");
MODULE_DESCRIPTION("Qualcomm Sensor Manager driver");
MODULE_LICENSE("GPL");
