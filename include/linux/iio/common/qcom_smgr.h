/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef __QCOM_SMGR_H__
#define __QCOM_SMGR_H__

#include <linux/completion.h>
#include <linux/iio/iio.h>
#include <linux/iio/types.h>
#include <linux/mutex.h>
#include <linux/soc/qcom/qmi.h>
#include <linux/types.h>

enum qcom_smgr_sensor_type {
	SNS_SMGR_SENSOR_TYPE_UNKNOWN,
	SNS_SMGR_SENSOR_TYPE_ACCEL,
	SNS_SMGR_SENSOR_TYPE_GYRO,
	SNS_SMGR_SENSOR_TYPE_MAG,
	SNS_SMGR_SENSOR_TYPE_PROX_LIGHT,
	SNS_SMGR_SENSOR_TYPE_PRESSURE,
	SNS_SMGR_SENSOR_TYPE_HALL_EFFECT,
	SNS_SMGR_SENSOR_TYPE_STEP_DETECTOR,
	SNS_SMGR_SENSOR_TYPE_STEP_COUNT,
	SNS_SMGR_SENSOR_TYPE_ACTIVITY,
	SNS_SMGR_SENSOR_TYPE_INACTIVITY,
	SNS_SMGR_SENSOR_TYPE_ELMYRA,
	SNS_SMGR_SENSOR_TYPE_DOUBLE_TAP,
	SNS_SMGR_SENSOR_TYPE_LONG_PRESS,
	SNS_SMGR_SENSOR_TYPE_SWIPE_UP,

	SNS_SMGR_SENSOR_TYPE_COUNT
};

enum qcom_smgr_data_type {
	SNS_SMGR_DATA_TYPE_PRIMARY,
	SNS_SMGR_DATA_TYPE_SECONDARY,

	SNS_SMGR_DATA_TYPE_COUNT
};

struct qcom_smgr_data_type_item {
	const char *name;
	const char *vendor;

	u32 range;

	size_t native_sample_rate_count;
	u16 *native_sample_rates;

	u16 max_sample_rate;
	u16 cur_sample_rate;
};

struct qcom_smgr_sensor {
	u8 id;
	enum qcom_smgr_sensor_type type;

	u8 data_type_count;
	/*
	 * PRIMARY is the sensor proper. SECONDARY is a second data type on the
	 * same sensor id -- on the prox/ALS part it is the ambient light, and
	 * it needs its own subscription and its own report id.
	 */
	struct qcom_smgr_data_type_item *data_types;

	struct iio_dev *iio_dev;

	/*
	 * Last report, kept so a raw read has something to return. SMGR only
	 * pushes, so without this there is no in_*_raw at all and consumers
	 * that poll -- iio-sensor-proxy's light and proximity drivers among
	 * them -- cannot see the sensor.
	 *
	 * Sized to match qcom_smgr_iio_data.values: a raw read indexes this by
	 * scan_index, and the magnetometer's synthesised heading sits at index
	 * 3, past the end of a three-element array.
	 */
	struct mutex lock;
	struct completion report;
	u32 last_values[4];
	bool have_report;

	/* Coalescing window for event-only sensors; see the report handler. */
	u64 last_event_ns;

	/*
	 * Buffering is refcounted because two things now ask for it: the
	 * sensor's own IIO buffer, and the magnetometer's compass channel,
	 * which needs the accelerometer streaming to compensate for tilt.
	 * Guarded by lock.
	 */
	unsigned int buffering_refs;

	/* Hard-iron correction, in the same Q16 units as the samples. */
	s32 calibbias[3];
};

struct qcom_smgr_iio_priv {
	struct qcom_smgr_sensor *sensor;

	int samp_freq_vals[3];

	/* set while this device holds a buffering ref on the accelerometer */
	bool tilt_ref;

	/*
	 * Event-only sensors have no buffer of their own to start the
	 * subscription, so enabling the event is what holds the buffering ref.
	 * Guarded by sensor->lock.
	 */
	bool event_enabled;
};


/*
 * values[3] is the magnetometer's synthesised heading (see the compass block
 * in qcom_smgr.c); every other sensor leaves it zero and never scans it.
 */
struct qcom_smgr_iio_data {
	u32 values[4];
	u64 timestamp;
};

struct qcom_smgr {
	struct device *dev;

	struct qmi_handle sns_smgr_hdl;
	struct sockaddr_qrtr sns_smgr_info;
	struct work_struct sns_smgr_work;

	u8 sensor_count;
	struct qcom_smgr_sensor *sensors;
};

#endif /* __QCOM_SMGR_H__ */
