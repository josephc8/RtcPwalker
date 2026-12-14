#include <stdint.h>
#include <algorithm>

#include <nds.h>
#include <nds/arm7/serial.h>

#include "arm7_rtcom_patch_uc11.h"
#include "rtcom.h"
#include "sys/_stdint.h"

// Delay (in swiDelay units) for each bit transfer
#define RTC_DELAY 48

#define RTC_CR8 *((vu8 *)0x4000138)
// Pin defines on RTC_CR
#define CS_0 (1 << 6)
#define CS_1 ((1 << 6) | (1 << 2))
#define SCK_0 (1 << 5)
#define SCK_1 ((1 << 5) | (1 << 1))
#define SIO_0 (1 << 4)
#define SIO_1 ((1 << 4) | (1 << 0))
#define SIO_out (1 << 4)
#define SIO_in (1)

#define RTC_READ_112 0x6D
#define RTC_WRITE_112 0x6C

#define RTC_READ_113 0x6F
#define RTC_WRITE_113 0x6E

#define RTC_READ_DATE_AND_TIME 0x65
#define RTC_READ_HOUR_MINUTE_SECOND 0x67
#define RTC_READ_ALARM_TIME_1 0x69
#define RTC_READ_ALARM_TIME_2 0x6B
#define RTC_WRITE_ALARM_TIME_2 0x6A

#define RTC_READ_COUNTER_EXT 0x71
#define RTC_READ_FOUT1_EXT 0x73
#define RTC_READ_FOUT2_EXT 0x75
#define RTC_READ_ALARM_DATE_1_EXT 0x79
#define RTC_READ_ALARM_DATE_2_EXT 0x7B

#define RTCOM_DATA_OUTPUT 0x27FF400
#define IRQ_JUMPTABLE_ADDR 0x3806A88

// an attempt to put global variables next to the code for easier memory control;
// be aware of the compiler error "unaligned opcodes detected in executable segment"
__attribute__((section(".text"))) static int RTCOM_STATE_TIMER = 0;
__attribute__((section(".text"))) static int RTCOM_RETRIES = 0;
__attribute__((section(".text"))) static bool RTCOM_OK = false;
// The IPC-sync IRQ handler that was installed before ours. On TWiLight this
// belongs to nds-bootstrap, which uses it to read the game from the SD card.
typedef void (*IrqHandler)(void);
__attribute__((section(".text"))) static IrqHandler PREV_IPCSYNC_HANDLER = 0;
// Diagnostics: did the Arm11 side ever answer the handshake?
__attribute__((section(".text"))) static bool RTCOM_HS_SEEN = false;
// Beep codes (played once, after startup finishes):
//   1 = success (short rising chime)
//   2 = Arm11 never answered (one long low tone)
//   3 = Arm11 answered but code upload failed (high beep, then low beep)
__attribute__((section(".text"))) static int BEEP_PATTERN = 0;
__attribute__((section(".text"))) static int BEEP_FRAME = 0;

#define SND13_CNT (*(vu32 *)0x040004D0)
#define SND13_TMR (*(vu16 *)0x040004D8)
#define BEEP_HIGH 0xF7D1 // ~1000 Hz
#define BEEP_LOW  0xE4BA // ~300 Hz

static void beepOn(u16 tmr) {
    SND13_CNT = 0;
    SND13_TMR = tmr;
    // volume 127, centred, 50% duty, PSG format, start
    SND13_CNT = 127u | (64u << 16) | (3u << 24) | (3u << 29) | (1u << 31);
}
static void beepOff() { SND13_CNT = 0; }

static void Beep_update() {
    if (!BEEP_PATTERN)
        return;
    int f = BEEP_FRAME++;
    switch (BEEP_PATTERN) {
    case 1: // success: a little rising "ta-da" chime (C5 E5 G5 C6), for Gabriel
        if (f == 0) beepOn(0xF05D);
        else if (f == 7) beepOn(0xF397);
        else if (f == 14) beepOn(0xF590);
        else if (f == 21) beepOn(0xF82E);
        else if (f >= 45) { beepOff(); BEEP_PATTERN = 0; }
        break;
    case 2: // one long low tone
        if (f == 0) beepOn(BEEP_LOW);
        else if (f >= 60) { beepOff(); BEEP_PATTERN = 0; }
        break;
    case 3: // high, then low
        if (f == 0) beepOn(BEEP_HIGH);
        else if (f == 15) beepOn(BEEP_LOW);
        else if (f >= 45) { beepOff(); BEEP_PATTERN = 0; }
        break;
    }
}
__attribute__((section(".text"))) static Ipc_proto *ipc_proto = (Ipc_proto *)RTCOM_DATA_OUTPUT;
__attribute__((section(".text"))) static bool fastMode = false;

static void waitByLoop(volatile int count) {
    // 1 loop = 10 cycles = ~0.3us ???
    while (--count > 0) {
    }
}

static void rtcTransferReversed(u8 *cmd, u32 cmdLen, u8 *result, u32 resultLen) {
    // Some games are sensitive to delays in the VBlank IRQ (the place where this code is called from)
    // to the point becoming literally unplayable (like graphics and timing glitches, etc).
    // To solve this problem we can reduce the following delays. As far as I know, they are completely unnecessary,
    // except one thing. The delays are needed when we're uploading code to Arm11 via RTCom,
    // otherwise there's a high chance of errors, the code may turn out to be corrupted during the transfer.
    // The worst part is these errors will be undetectable (normally they are supposed to be signaled by RTCom).
    // So use large delays to upload code into Arm11 (just once, at startup),
    // and then small delays (or none at all) to simply read the CPad stuff, etc each frame.
    int initDelay = 2;
    // Slower than the original 14 during startup, for a more reliable code upload
    int bitTransferDelay = fastMode ? 1 : 28;

    // Raise CS
    RTC_CR8 = CS_0 | SCK_1 | SIO_1;
    waitByLoop(initDelay);
    RTC_CR8 = CS_1 | SCK_1 | SIO_1;
    waitByLoop(initDelay);

    // Write command byte (high bit first)
    u8 data = *cmd++;

    for (u32 bit = 0; bit < 8; bit++) {
        RTC_CR8 = CS_1 | SCK_0 | SIO_out | (data >> 7);
        waitByLoop(bitTransferDelay);

        RTC_CR8 = CS_1 | SCK_1 | SIO_out | (data >> 7);
        waitByLoop(bitTransferDelay);

        data <<= 1;
    }
    // Write parameter bytes (high bit first)
    for (; cmdLen > 1; cmdLen--) {
        data = *cmd++;
        for (u32 bit = 0; bit < 8; bit++) {
            RTC_CR8 = CS_1 | SCK_0 | SIO_out | (data >> 7);
            waitByLoop(bitTransferDelay);

            RTC_CR8 = CS_1 | SCK_1 | SIO_out | (data >> 7);
            waitByLoop(bitTransferDelay);

            data <<= 1;
        }
    }

    // Read result bytes (high bit first)
    for (; resultLen > 0; resultLen--) {
        data = 0;
        for (u32 bit = 0; bit < 8; bit++) {
            RTC_CR8 = CS_1 | SCK_0;
            waitByLoop(bitTransferDelay);

            RTC_CR8 = CS_1 | SCK_1;
            waitByLoop(bitTransferDelay);

            data <<= 1;
            if (RTC_CR8 & SIO_in)
                data |= 1;
        }
        *result++ = data;
    }

    // Finish up by dropping CS low
    waitByLoop(initDelay);
    RTC_CR8 = CS_0 | SCK_1;
    waitByLoop(initDelay);
}

static u8 readReg112() {
    u8 readCmd = RTC_READ_112;
    u8 readVal = 0;
    rtcTransferReversed(&readCmd, 1, &readVal, 1);
    return readVal;
}

static void writeReg112(u8 val) {
    u8 command[2] = {RTC_WRITE_112, val};
    rtcTransferReversed(command, 2, 0, 0);
}

static u8 readReg113() {
    u8 readCmd = RTC_READ_113;
    u8 readVal = 0;
    rtcTransferReversed(&readCmd, 1, &readVal, 1);
    return readVal;
}

static void writeReg113(u8 val) {
    u8 command[2] = {RTC_WRITE_113, val};
    rtcTransferReversed(command, 2, 0, 0);
}

u16 rtcom_beginComm() {
    u16 old_reg_rcnt = REG_RCNT;
    REG_IF = IRQ_NETWORK;
    REG_RCNT = 0x8100; // enable irq
    REG_IF = IRQ_NETWORK;
    return old_reg_rcnt;
}

void rtcom_endComm(u16 old_reg_rcnt) {
    REG_IF = IRQ_NETWORK;
    REG_RCNT = old_reg_rcnt;
}

u8 rtcom_getData() { return readReg112(); }

bool rtcom_waitStatus(u8 status) {
    // int timeout = 50000;
    int timeout = 2062500;
    do {
        // each iteration takes ~11 cycles

        if (!(REG_IF & IRQ_NETWORK))
            continue;

        REG_IF = IRQ_NETWORK;
        return status == readReg113();
    } while (--timeout);

    REG_IF = IRQ_NETWORK;
    return false;
}

void rtcom_requestAsync(u8 request) { writeReg113(request); }

void rtcom_requestAsync(u8 request, u8 param) {
    writeReg112(param);
    writeReg113(request);
}

bool rtcom_request(u8 request) {
    rtcom_requestAsync(request);
    return rtcom_waitAck();
}

bool rtcom_request(u8 request, u8 param) {
    rtcom_requestAsync(request, param);
    return rtcom_waitAck();
}

bool rtcom_requestKill() {
    rtcom_requestAsync(RTCOM_REQ_SYNC_KIL);
    return rtcom_waitReady();
}

void rtcom_signalDone() { writeReg113(RTCOM_STAT_DONE); }

bool rtcom_uploadUCode(const void *uCode, u32 length) {
    if (!rtcom_request(RTCOM_REQ_UPLOAD_UCODE, length & 0xFF))
        return false;

    if (!rtcom_requestNext((length >> 8) & 0xFF))
        return false;

    if (!rtcom_requestNext((length >> 16) & 0xFF))
        return false;

    if (!rtcom_requestNext((length >> 24) & 0xFF))
        return false;

    const u8 *pCode = (const u8 *)uCode;
    for (u32 i = 0; i < length; i++)
        if (!rtcom_requestNext(*pCode++))
            return false;

    // finish uploading
    rtcom_requestAsync(RTCOM_REQ_KEEPALIVE);
    if (!rtcom_waitDone())
        return false;

    // make it executable
    return rtcom_request(RTCOM_REQ_FINISH_UCODE);
}

bool rtcom_executeUCode(u8 param) { return rtcom_request(RTCOM_REQ_EXECUTE_UCODE, param); }

// ----------------------------------------------------------------------------------
// ----------------------------------------------------------------------------------
// ----------------------------------------------------------------------------------

void readTimer2(u8 *readVal, u32 readValLen) {
    u8 readCmd = RTC_READ_ALARM_TIME_2;
    rtcTransferReversed(&readCmd, 1, readVal, readValLen);
}

void writeTimer2(u8 *writeVal) {
	u8 writeCmd[4] = {RTC_WRITE_ALARM_TIME_2, writeVal[0], writeVal[1], writeVal[2]};
	rtcTransferReversed(writeCmd, 4, 0, 0);
}

// New 3DS fix: the original version looped here forever (inside a critical
// section, from the VBlank handler) until the upload succeeded, which froze the
// game at boot whenever the Arm11 side wasn't ready yet. Now it makes a bounded
// number of attempts and reports failure; Update_RTCom retries a bit later.
bool Init_RTCom() {
    int savedIrq = enterCriticalSection();
    bool ok = false;
    for (int attempt = 0; attempt < 1 && !ok; attempt++) {
        u16 old_crtc = rtcom_beginComm();

        // Reset the Arm11 side first. If an earlier attempt failed partway
        // through the code upload, Arm11 is left waiting for the rest of it and
        // ignores new handshakes forever (the original code never reset it,
        // which is why one failed boot meant the game froze for good).
        rtcom_requestAsync(RTCOM_REQ_SYNC_KIL);
        rtcom_waitReady();

        // Keep each attempt short so a not-ready Arm11 can't stall the game
        // for long; Update_RTCom will call us again shortly.
        int trycount = 3;

        do {
            rtcom_requestAsync(1); // request communication from rtcom
            if (rtcom_waitStatus(RTCOM_STAT_DONE)) {
                break;
            }
        } while (--trycount);

        if (trycount) {
            RTCOM_HS_SEEN = true;
            trycount = 10;
            do {
                if (rtcom_uploadUCode(arm7_rtcom_patch_uc11, arm7_rtcom_patch_uc11_size)) {
                    break;
                }
            } while (--trycount);
        }

        rtcom_endComm(old_crtc);
        ok = trycount > 0;
    }
    leaveCriticalSection(savedIrq);
    return ok;
}

void Execute_Code_Async_via_RTCom(int param) {
    int savedIrq = enterCriticalSection();
    {
        // It may take relatively a long time to execute for Arm11
        // Don't wait for the answer, otherwise sound glitches might come up
        //  (if the Surround or Headphones audio modes are turned on).
        // Arm11 should release/kill the connection automatically
        u16 old_rcnt = rtcom_beginComm();
        rtcom_requestAsync(RTCOM_REQ_EXECUTE_UCODE, param);
        rtcom_endComm(old_rcnt);
    }
    leaveCriticalSection(savedIrq);
}

__attribute__((target("arm"))) static void Ir_service_own();

// Shared IPC-sync handler: TWiLight's loader (nds-bootstrap) also uses this IRQ
// to load game data from the SD card. The original patch replaced its handler
// outright, so the first time the game loaded new data after startup (title
// screen, Pokewalker menu) it waited forever: white or black screen.
// Now we serve our own requests and always pass the IRQ on to the old handler.
__attribute__((target("arm"))) void Ir_service() {
	if (ipc_proto->flags == 0xF)
		Ir_service_own();
	if (PREV_IPCSYNC_HANDLER)
		PREV_IPCSYNC_HANDLER();
}

__attribute__((target("arm"))) static void Ir_service_own() {

	// If the Arm11 side never came up, answer "no data" right away so the game
	// reports a failed connection instead of waiting forever (frozen screen).
	if (!RTCOM_OK) {
		ipc_proto->size = 0;
		ipc_proto->flags = 0xF0;
		return;
	}

	int savedIrq = enterCriticalSection();
	u8 tc = 0;
	u16 old_crtc = rtcom_beginComm();
	switch (ipc_proto->opcode) {
		// Send data
		case 1:
			rtcom_executeUCode(1);
			rtcom_requestNext(ipc_proto->size);
			for (u8 i = 0; i < ipc_proto->size; i += 4) {
				writeTimer2((u8 *)(ipc_proto->data + i + 1));
				rtcom_requestNext(ipc_proto->data[i]);
			}
			break;
		// Recv data
		case 2:
			rtcom_executeUCode(2);
			tc = rtcom_getData();
			for (u8 i = 0; i < tc; i += 3) {
				rtcom_requestNext();
				ipc_proto->data[i++] = rtcom_getData();
				readTimer2((u8 *)(ipc_proto->data + i), 3);
			}
			ipc_proto->size = tc;
			break;
		// beginComm and endComm
		case 3:
		case 4:
			rtcom_executeUCode(ipc_proto->opcode);
			break;
	}
	rtcom_endComm(old_crtc);
	rtcom_requestKill();
	rtcom_signalDone();
	leaveCriticalSection(savedIrq);

	ipc_proto->flags = 0xF0;
}

__attribute__((target("arm"))) void Update_RTCom() {
    // Steps: Wait; Upload the code to Arm11;
    //        Wait; Start the IR service handler;
    enum RtcomStateTime {
        Start = 0,
        UploadCode = 200,
		IrReady = UploadCode + 800,
		Finish = IrReady + 1
    };

    Beep_update();

    switch (RTCOM_STATE_TIMER) {
    case UploadCode:
        if (Init_RTCom()) {
            RTCOM_OK = true;
            BEEP_PATTERN = 1;
            BEEP_FRAME = 0;
            RTCOM_STATE_TIMER += 1;
        } else if (RTCOM_RETRIES < 8) {
            // Arm11 not ready: try again in ~1 second instead of hanging
            RTCOM_RETRIES += 1;
            RTCOM_STATE_TIMER = UploadCode - 60;
        } else {
            // Give up: still install the IR handler, which will report
            // "no data" (see Ir_service) so the game doesn't hang
            BEEP_PATTERN = RTCOM_HS_SEEN ? 3 : 2;
            BEEP_FRAME = 0;
            RTCOM_STATE_TIMER = IrReady;
        }
        break;
    case IrReady:
		// Overwrite the IRQ handler jumptable entry for IPCSYNC
		fastMode = true;
		{
			IrqHandler cur = (IrqHandler)((u32 **) IRQ_JUMPTABLE_ADDR)[16];
			if (cur != (IrqHandler)Ir_service)
				PREV_IPCSYNC_HANDLER = cur;
		}
		((u32 **) IRQ_JUMPTABLE_ADDR)[16] = (u32 *) Ir_service;
		// Ir_service();
		RTCOM_STATE_TIMER += 1;
        break;
	case Finish:
		return;
    default:
        RTCOM_STATE_TIMER += 1;
        break;
    }
}
