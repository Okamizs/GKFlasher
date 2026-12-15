/*
 * SIM2K-141 (Genesis Coupe 2.0T BK1) open reader block.
 * Written from docs/SIM2K141_reader.md. Runs from 0x060040 after the bootloader's reset, brings
 * up the clock and TouCAN A, and serves a minimal KWP2000-over-ISO-TP set on 7E0/7E8:
 *   81, 10 85, 3E, 23 (ReadMemoryByAddress, flash 0x000000-0x1FFFFF), 11 90.
 * Everything is polled; the watchdog is serviced in every wait loop.
 *
 * First thing (already running from RAM): erase the flash sector at 0x060000 that holds this
 * block, so the next reset - 11 90, a key cycle or a crash - starts the normal program again.
 */
#include <stdint.h>

#define R8(a)   (*(volatile uint8_t  *)(a))
#define R16(a)  (*(volatile uint16_t *)(a))
#define R32(a)  (*(volatile uint32_t *)(a))

/* MPC5xx with the internal register block at 0x400000 */
#define SWSR        0x6FC00E            /* software watchdog service */
#define PLPRCRK     0x6FC384            /* PLL register key */
#define PLPRCR      0x6FC284            /* PLL control */
#define CAN         0x707080            /* TouCAN A */
#define CAN_MCR     (CAN + 0x00)
#define CAN_CTRL0   (CAN + 0x06)
#define CAN_CTRL1   (CAN + 0x07)
#define CAN_PRESDIV (CAN + 0x08)
#define CAN_CTRL2   (CAN + 0x09)
#define CAN_TIMER   (CAN + 0x0A)
#define CAN_MASK0   (CAN + 0x10)        /* 0x10-0x1A: global, buffer 14 and 15 masks */
#define CAN_ESTAT   (CAN + 0x20)
#define CAN_IMASK   (CAN + 0x22)
#define CAN_IFLAG   (CAN + 0x24)
#define MB(n)       (0x707100 + 16 * (n))
#define MB_CS(n)    (MB(n) + 1)         /* CODE << 4 | LEN */
#define MB_IDH(n)   (MB(n) + 2)
#define MB_IDL(n)   (MB(n) + 4)
#define MB_DATA(n)  (MB(n) + 6)

/* external flash, JEDEC command set on a 32-bit bus */
#define FL_UNLOCK1  0x1554
#define FL_UNLOCK2  0x0AA8
#define STAGING     0x060000u

#define RX_ID       0x7E0
#define TX_ID       0x7E8
#define FLASH_END   0x200000u

static uint8_t rsp[260];

static void kick(void)
{
	R16(SWSR) = 0x556C;
	R16(SWSR) = 0xAA39;
}

/* sector erase + data polling (DQ7 = done, DQ5 = time limit). Returns 1 when erased. */
static int erase_staging(void)
{
	R32(FL_UNLOCK1) = 0xAA; R32(FL_UNLOCK2) = 0x55; R32(FL_UNLOCK1) = 0x80;
	R32(FL_UNLOCK1) = 0xAA; R32(FL_UNLOCK2) = 0x55; R32(STAGING) = 0x30;
	for (uint32_t i = 0; i < 20000000u; i++) {
		kick();
		uint32_t v = R32(STAGING);
		if (v & 0x80) return 1;
		if (v & 0x20) return (R32(STAGING) & 0x80) != 0;
	}
	return 0;
}

static void can_init(void)
{
	R16(CAN_MCR) = 0x0200;                       /* soft reset */
	for (int i = 0; i < 1000 && (R16(CAN_MCR) & 0x0200); i++) kick();
	R8(CAN_CTRL0) = 0x02;
	R8(CAN_CTRL1) = 0x05;
	R8(CAN_PRESDIV) = 0x03;
	R8(CAN_CTRL2) = 0xD3;                        /* 500 kbit/s at the clock set below */
	for (int n = 0; n < 16; n++) R8(MB_CS(n)) = 0x00;
	R16(MB_IDH(0)) = RX_ID << 5; R16(MB_IDL(0)) = 0; R8(MB_CS(0)) = 0x40;   /* receive, empty */
	R16(MB_IDH(1)) = TX_ID << 5; R16(MB_IDL(1)) = 0; R8(MB_CS(1)) = 0x80;   /* transmit, idle */
	for (int i = 0; i < 6; i++) R16(CAN_MASK0 + 2 * i) = 0xFFFF;
	R16(CAN_ESTAT) = 0;
	R16(CAN_IMASK) = 0;
	R16(CAN_IFLAG) = 0;
	R16(CAN_MCR) = 0x0000;                       /* run */
}

/* wait for a received frame in MB0; returns its length, data copied to d[8] */
static int can_recv(uint8_t *d)
{
	while (!(R16(CAN_IFLAG) & 0x0001)) kick();
	uint8_t cs = R8(MB_CS(0));
	int len = cs & 0x0F;
	if (len > 8) len = 8;
	for (int i = 0; i < 8; i++) d[i] = R8(MB_DATA(0) + i);
	(void)R16(CAN_TIMER);                        /* release the buffer lock */
	R16(CAN_IFLAG) = (uint16_t)~0x0001;          /* clear our flag only */
	R8(MB_CS(0)) = 0x40;                         /* re-arm */
	return len;
}

static void can_send(const uint8_t *d)
{
	for (int i = 0; i < 8; i++) R8(MB_DATA(1) + i) = d[i];
	R16(MB_IDH(1)) = TX_ID << 5;
	R8(MB_CS(1)) = 0xC8;                         /* transmit, 8 bytes (padded) */
	while (!(R16(CAN_IFLAG) & 0x0002)) kick();
	R16(CAN_IFLAG) = (uint16_t)~0x0002;
}

/* ISO-TP send: single frame or first frame + consecutive frames after the tester's flow control */
static void isotp_send(const uint8_t *p, int n)
{
	uint8_t f[8] = {0};
	if (n <= 7) {
		f[0] = (uint8_t)n;
		for (int i = 0; i < n; i++) f[1 + i] = p[i];
		can_send(f);
		return;
	}
	f[0] = 0x10 | (uint8_t)(n >> 8); f[1] = (uint8_t)n;
	for (int i = 0; i < 6; i++) f[2 + i] = p[i];
	can_send(f);
	uint8_t fc[8];
	do { can_recv(fc); } while ((fc[0] & 0xF0) != 0x30);   /* wait for flow control */
	int pos = 6; uint8_t sn = 1;
	while (pos < n) {
		for (int i = 0; i < 8; i++) f[i] = 0;
		f[0] = 0x20 | (sn++ & 0x0F);
		for (int i = 0; i < 7 && pos < n; i++) f[1 + i] = p[pos++];
		can_send(f);
	}
}

static void negative(uint8_t sid, uint8_t code)
{
	uint8_t r[3] = {0x7F, sid, code};
	isotp_send(r, 3);
}

void reader_main(void)
{
	kick();
	/* If the erase fails, put the flash back in read mode (F0) and try again. Should it still fail,
	   GKFlasher notices after 11 90: the ECU then restarts into this reader instead of its program. */
	for (int attempt = 0; attempt < 3 && !erase_staging(); attempt++) {
		R32(STAGING) = 0xF0;
		kick();
	}
	R32(PLPRCRK) = 0x55CCAA33;                   /* unlock, then set the clock the CAN timing expects */
	R32(PLPRCR) = 0x00D040C0;
	can_init();

	uint8_t f[8];
	for (;;) {
		can_recv(f);
		if ((f[0] & 0xF0) != 0x00) continue;     /* only single-frame requests are used */
		int n = f[0] & 0x0F;
		if (n < 1 || n > 7) continue;
		uint8_t *q = &f[1];
		uint8_t sid = q[0];

		switch (sid) {
		case 0x81:
			rsp[0] = 0xC1; rsp[1] = 0x43; rsp[2] = 0x4C;
			isotp_send(rsp, 3);
			break;
		case 0x10:
			if (n == 2 && q[1] == 0x85) { rsp[0] = 0x50; rsp[1] = 0x85; isotp_send(rsp, 2); }
			else negative(sid, 0x12);
			break;
		case 0x3E:
			rsp[0] = 0x7E; isotp_send(rsp, 1);
			break;
		case 0x23: {
			if (n != 5) { negative(sid, 0x12); break; }
			uint32_t a = ((uint32_t)q[1] << 16) | ((uint32_t)q[2] << 8) | q[3];
			uint32_t len = q[4];
			if (len == 0 || len > 0xFE) { negative(sid, 0x12); break; }
			if (a + len > FLASH_END) { negative(sid, 0x31); break; }
			rsp[0] = 0x63;
			for (uint32_t i = 0; i < len; i++) rsp[1 + i] = R8(a + i);
			isotp_send(rsp, (int)len + 1);
			break;
		}
		case 0x11:
			if (n == 2 && q[1] == 0x90) {
				rsp[0] = 0x51; rsp[1] = 0x90; isotp_send(rsp, 2);
				for (volatile int i = 0; i < 2000; i++) kick();   /* let the frame go out */
				((void (*)(void))0x100)();                        /* restart through the reset vector */
			} else negative(sid, 0x12);
			break;
		default:
			negative(sid, 0x11);
		}
	}
}
