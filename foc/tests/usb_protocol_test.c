#include "usb_driver.h"

#include <assert.h>

static UsbFrame received[4];
static size_t received_count;

static void capture(const UsbFrame *frame)
{
	assert(received_count < sizeof(received) / sizeof(received[0]));
	received[received_count++] = *frame;
}

int main(void)
{
	const uint8_t stream[] = {
		USB_CMD_SET_TORQUE, 0x00, 0x00, 0xc0, 0x40,
		USB_CMD_VOFA_MASK_LO, 0xff, 0xff, 0xff, 0xff,
		USB_CMD_SET_VELOCITY, 0x00, 0x00, 0x80, 0x7f,
		USB_CMD_MOTOR_DISABLE, 0x00, 0x00, 0x00, 0x00,
	};
	float value;

	/* A receive callback can end in the middle of a command. */
	for (size_t split = 0; split <= sizeof(stream); split++) {
		usb_frame_reader_t reader = { 0 };

		received_count = 0;
		usb_frame_receive(&reader, stream, split, capture);
		assert(received_count == split / USB_FRAME_SIZE);
		usb_frame_receive(&reader, stream + split,
				  sizeof(stream) - split, capture);
		assert(reader.used == 0U);
		assert(received_count == 4U);
		assert(received[0].id == USB_CMD_SET_TORQUE);
		assert(usb_frame_float(&received[0], &value) && value == 6.0f);
		assert(received[1].id == USB_CMD_VOFA_MASK_LO);
		assert(usb_frame_payload(&received[1]) == UINT32_MAX);
		assert(!usb_frame_float(&received[1], &value));
		assert(received[2].id == USB_CMD_SET_VELOCITY);
		assert(!usb_frame_float(&received[2], &value));
		assert(received[3].id == USB_CMD_MOTOR_DISABLE);
	}
	return 0;
}
