#include "usb_driver.h"

#include <math.h>
#include <string.h>

_Static_assert(sizeof(float) == USB_FRAME_PAYLOAD_SIZE,
	       "USB scalar commands require float32");

void usb_frame_receive(usb_frame_reader_t *reader, const uint8_t *data,
		       size_t len, void (*dispatch)(const UsbFrame *))
{
	while (len != 0U) {
		size_t count = USB_FRAME_SIZE - reader->used;

		if (count > len)
			count = len;
		memcpy(reader->bytes + reader->used, data, count);
		reader->used += (uint8_t)count;
		data += count;
		len -= count;
		if (reader->used == USB_FRAME_SIZE) {
			UsbFrame frame;

			frame.id = reader->bytes[0];
			memcpy(frame.data, reader->bytes + 1,
			       sizeof(frame.data));
			reader->used = 0U;
			dispatch(&frame);
		}
	}
}

uint32_t usb_frame_payload(const UsbFrame *frame)
{
	return (uint32_t)frame->data[0] | (uint32_t)frame->data[1] << 8U |
		(uint32_t)frame->data[2] << 16U |
		(uint32_t)frame->data[3] << 24U;
}

bool usb_frame_float(const UsbFrame *frame, float *value)
{
	uint32_t bits = usb_frame_payload(frame);

	memcpy(value, &bits, sizeof(bits));
	return isfinite(*value);
}
