#include <stddef.h>

#include "a11ucode.h"
#include "main_stuff.h"
#include "i2c.h"

// IR I2C registers
#define REG_FIFO	0x00	// Receive / Transmit Holding Register
#define REG_DLL		0x00	// Baudrate Divisor Latch Register Low
#define REG_IER		0x08	// Interrupt Enable Register
#define REG_DLH		0x08	// Baudrate Divisor Latch Register High
#define REG_FCR		0x10	// FIFO Control Register
#define REG_EFR		0x10	// Enhanced Feature Register
#define REG_LCR		0x18	// Line Control Register
#define REG_MCR		0x20	// Modem Control Register
#define REG_LSR		0x28	// Line Status Register
#define REG_TXLVL	0x40	// Transmitter FIFO Level Register
#define REG_RXLVL	0x48	// Receiver FIFO Level Register
#define REG_IOSTATE	0x58	// IOState Register
#define	REG_EFCR	0x78	// Extra Features Control Register

#define	RX_MAX_WAIT	40

u8 ir_buffer[136];
static u8 ir_buffer_size = 0;

static inline void sleep(vu32 n) {
	while (n--);
}

// New 3DS fix: busy-wait delays were tuned on an Old 3DS (268 MHz ARM11).
// The New 3DS can run up to 3x faster, which shortens them; pwalkerHax uses
// ~2 ms sleeps here. Scale up so the delay is long enough on either model.
#define SETTLE_DELAY 400000u

// Upper bound for register polling loops (each iteration is one I2C read).
#define POLL_LIMIT 20000u

void ir_init() {
	I2C_init();

	// Disable transmitter and receiver
	I2C_write(REG_EFCR, 0x06);
	// Clear and disable FIFOs
	I2C_write(REG_FCR, 0x06);
	sleep(SETTLE_DELAY);

	// Disable sleep mode
	I2C_write(REG_IER, 0);
	I2C_write(REG_IOSTATE, 0);

	// Set baud rate
	// Enable access to DLL and DLH
	I2C_write(REG_LCR, 0x03 | BIT(7));
	I2C_write(REG_DLL, 10);
	I2C_write(REG_DLH, 0);
	I2C_write(REG_LCR, 0x03);

	sleep(SETTLE_DELAY);

	// Read DLL and DLH
	I2C_write(REG_LCR, 0x03 | BIT(7));
	I2C_read(REG_DLL);
	I2C_read(REG_DLH);
	I2C_write(REG_LCR, 0x03);

	// Re-write baud rate, just to be sure
	I2C_write(REG_LCR, 0x03 | BIT(7));
	I2C_write(REG_DLL, 10);
	I2C_write(REG_DLH, 0);
	I2C_write(REG_LCR, 0x03);

	// Enable sleep mode
	I2C_write(REG_IER, BIT(4));
	I2C_write(REG_IOSTATE, BIT(0));
}

void ir_beginComm() {
	static u8 inited = 0;
	if (!inited)
		ir_init();
	inited = 1;

	// Disable sleep mode
	I2C_write(REG_IER, 0);
	// IOState must be 0
	I2C_write(REG_IOSTATE, 0);
	// Reset and enable FIFO
	I2C_write(REG_FCR, 0x07);

	ir_buffer_size = 0;
}

void ir_endComm() {
	// Reset and disable FIFO
	I2C_write(REG_FCR, 0x06);
	// Enable sleep mode
	I2C_write(REG_IER, BIT(4));
	I2C_write(REG_IOSTATE, BIT(0));
}

static inline u8 rx(u16 timeout) {
	u8 *ptr = ir_buffer, tc = 0, rxlvl;
	u16 i;

	do {
		i = 0;
		rxlvl = 0;
		while (i++ < timeout) {
			rxlvl = I2C_read(REG_RXLVL);
			if (rxlvl == 0xFF)	// failed I2C read
				rxlvl = 0;
			if (rxlvl)
				break;
		}
		if (!rxlvl)
			break;
		timeout = RX_MAX_WAIT;
		// never overflow ir_buffer
		if (tc + rxlvl > 136)
			rxlvl = 136 - tc;

		I2C_readArray(REG_FIFO, ptr, rxlvl);
		ptr += rxlvl;
		tc += rxlvl;
	} while (tc < 136);

	return tc;
}

// Send data using IR and start listening for incoming data
void ir_send(u8 size) {
	u8 *ptr = ir_buffer, tc;

	// Enable transmitter / Disable receiver
	I2C_write(REG_EFCR, 0x02);

	if (size <= 64) {
		I2C_writeArray(REG_FIFO, ptr, size);
	} else {
		u8 txlvl, to_send;
		u32 guard = POLL_LIMIT;
		do {
			txlvl = I2C_read(REG_TXLVL);
			// 0xFF means the I2C read failed: treat as "no room yet"
			if (txlvl == 0xFF)
				txlvl = 0;
			if (txlvl) {
				to_send = size > txlvl ? txlvl : size;
				I2C_writeArray(REG_FIFO, ptr, to_send);
				ptr += to_send;
				size -= to_send;
				guard = POLL_LIMIT;
			}
		} while (size && --guard);
	}

	// Wait until THR and TSR are empty (bounded)
	{
		u32 guard = POLL_LIMIT;
		while (!(I2C_read(REG_LSR) & BIT(6)) && --guard);
	}

	// Enable receiver / Disable transmitter
	I2C_write(REG_EFCR, 0x04);

	tc = rx(1000);

	// Disable transmitter and receiver
	I2C_write(REG_EFCR, 0x06);

	ir_buffer_size = tc;
}

u8 ir_recv() {
	u8 tc;
	if (ir_buffer_size) {
		tc = ir_buffer_size;
		ir_buffer_size = 0;
		return tc;
	}

	// Reset and enable FIFO
	I2C_write(REG_FCR, 0x07);
	// Enable receiver
	I2C_write(REG_EFCR, 0x04);

	tc = rx(RX_MAX_WAIT);

	return tc;
}
