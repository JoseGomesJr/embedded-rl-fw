#include <zephyr/ztest.h>
#include <zephyr/sys/byteorder.h>
#include <ybproto.h>

static int feed_all(struct ybp_parser *p, const uint8_t *b, size_t n, uint8_t *id,
		    const uint8_t **d, uint8_t *len)
{
	int frames = 0;

	for (size_t i = 0; i < n; i++) {
		frames += ybp_feed(p, b[i], id, d, len);
	}
	return frames;
}

ZTEST(ybproto, test_roundtrip_with_noise)
{
	const uint8_t pwm[] = {0x18, 0xFC, 0xE8, 0x03}; /* -1000, 1000 */
	uint8_t buf[64] = {0x00, 0xBB, 0x12}; /* lixo antes do frame */
	size_t n = ybp_encode(&buf[3], YBP_ID_MOTOR_PWM, pwm, sizeof(pwm));
	struct ybp_parser p = {0};
	uint8_t id, len;
	const uint8_t *d;

	zassert_equal(n, 9);
	zassert_equal(feed_all(&p, buf, n + 3, &id, &d, &len), 1);
	zassert_equal(id, YBP_ID_MOTOR_PWM);
	zassert_mem_equal(d, pwm, sizeof(pwm));
}

ZTEST(ybproto, test_factory_frame)
{
	/* 0x05 start report, exemplo da planilha: 55 05 02 01 00 01 BB */
	const uint8_t f[] = {0x55, 0x05, 0x02, 0x01, 0x00, 0x01, 0xBB};
	struct ybp_parser p = {0};
	uint8_t id, len;
	const uint8_t *d;

	zassert_equal(feed_all(&p, f, sizeof(f), &id, &d, &len), 1);
	zassert_equal(id, YBP_ID_REPORT);
	zassert_equal(len, 2);
}

ZTEST(ybproto, test_rejects_bad_frames)
{
	const uint8_t data[] = {1, 2, 3};
	uint8_t f[16];
	size_t n = ybp_encode(f, YBP_ID_BEEP, data, sizeof(data));
	struct ybp_parser p = {0};
	uint8_t id, len;
	const uint8_t *d;

	f[n - 2] ^= 1; /* checksum */
	zassert_equal(feed_all(&p, f, n, &id, &d, &len), 0);
	f[n - 2] ^= 1;
	f[n - 1] = 0xAA; /* trailer */
	zassert_equal(feed_all(&p, f, n, &id, &d, &len), 0);
	f[n - 1] = YBP_TAIL;
	zassert_equal(feed_all(&p, f, n, &id, &d, &len), 1, "parser recupera após erros");

	const uint8_t big[] = {0x55, 0x07, 36}; /* LEN + 5 > 40 */
	zassert_equal(feed_all(&p, big, sizeof(big), &id, &d, &len), 0);
	zassert_equal(p.count, 0);
	zassert_equal(ybp_encode(f, 1, data, YBP_MAX_DATA + 1), 0);
}

ZTEST(ybproto, test_obs_frame)
{
	uint8_t d[YBP_OBS_LEN], f[YBP_MAX_FRAME];
	struct ybp_parser p = {0};
	uint8_t id, len;
	const uint8_t *data;

	sys_put_le16(65535, &d[YBP_OBS_SEQ]);
	sys_put_le16((uint16_t)-1234, &d[YBP_OBS_ANGLE]);
	sys_put_le16((uint16_t)-75, &d[YBP_OBS_GYRO]);
	sys_put_le16(300, &d[YBP_OBS_GZ]);
	sys_put_le16((uint16_t)-3, &d[YBP_OBS_ENC_L]);
	sys_put_le16(4, &d[YBP_OBS_ENC_R]);
	sys_put_le32((uint32_t)-100000, &d[YBP_OBS_CNT_L]);
	sys_put_le32(123456, &d[YBP_OBS_CNT_R]);
	d[YBP_OBS_FLAGS] = YBP_FLAG_EXTERNAL;

	size_t n = ybp_encode(f, YBP_ID_OBS, d, sizeof(d));

	zassert_equal(n, YBP_OBS_LEN + 5);
	zassert_equal(feed_all(&p, f, n, &id, &data, &len), 1);
	zassert_equal(id, YBP_ID_OBS);
	zassert_equal(len, YBP_OBS_LEN);
	zassert_equal(sys_get_le16(&data[YBP_OBS_SEQ]), 65535);
	zassert_equal((int16_t)sys_get_le16(&data[YBP_OBS_ANGLE]), -1234);
	zassert_equal((int16_t)sys_get_le16(&data[YBP_OBS_GYRO]), -75);
	zassert_equal((int16_t)sys_get_le16(&data[YBP_OBS_GZ]), 300);
	zassert_equal((int16_t)sys_get_le16(&data[YBP_OBS_ENC_L]), -3);
	zassert_equal((int16_t)sys_get_le16(&data[YBP_OBS_ENC_R]), 4);
	zassert_equal((int32_t)sys_get_le32(&data[YBP_OBS_CNT_L]), -100000);
	zassert_equal((int32_t)sys_get_le32(&data[YBP_OBS_CNT_R]), 123456);
	zassert_equal(data[YBP_OBS_FLAGS], YBP_FLAG_EXTERNAL);
}

ZTEST_SUITE(ybproto, NULL, NULL, NULL, NULL, NULL);
