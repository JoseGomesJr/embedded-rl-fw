#include <string.h>
#include <zephyr/sys/util.h>
#include <ybproto.h>

static uint8_t sum(const uint8_t *d, uint8_t n)
{
	uint8_t s = 0;

	while (n--) {
		s += *d++;
	}
	return s;
}

size_t ybp_encode(uint8_t *out, uint8_t id, const uint8_t *data, uint8_t len)
{
	if (len > YBP_MAX_DATA) {
		return 0;
	}
	out[0] = YBP_HEAD;
	out[1] = id;
	out[2] = len;
	memcpy(&out[3], data, len);
	out[3 + len] = sum(data, len);
	out[4 + len] = YBP_TAIL;
	return len + 5;
}

bool ybp_feed(struct ybp_parser *p, uint8_t byte, uint8_t *id, const uint8_t **data, uint8_t *len)
{
	if (p->count == 0 && byte != YBP_HEAD) {
		return false;
	}
	p->buf[p->count++] = byte;

	if (p->count == 3) {
		p->total = byte + 5;
		if (p->total > YBP_MAX_FRAME) {
			p->count = 0;
			return false;
		}
	}
	if (p->count < 3 || p->count < p->total) {
		return false;
	}

	p->count = 0;
	uint8_t n = p->buf[2];

	if (p->buf[p->total - 1] != YBP_TAIL || p->buf[3 + n] != sum(&p->buf[3], n)) {
		return false;
	}
	*id = p->buf[1];
	*data = &p->buf[3];
	*len = n;
	return true;
}
