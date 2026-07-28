#include "switch2_wake.h"

#include <Adafruit_LittleFS.h>
#include <Adafruit_TinyUSB.h>
#include <InternalFileSystem.h>
#include <Arduino.h>
#include <stddef.h>
#include <string.h>

#include "radio.h"
#include "rf_link.h"

using namespace Adafruit_LittleFS_Namespace;

#define SWITCH2_WAKE_FILE "/switch2-wake.bin"
#define SWITCH2_WAKE_MAGIC 0x324B5753UL
#define SWITCH2_WAKE_VERSION 2
#define SWITCH2_WAKE_MAX_PAYLOAD 37
#define SWITCH2_WAKE_SCAN_US 25000u
#define SWITCH2_WAKE_REPLAY_DELAY_MS 1500u
#define SWITCH2_WAKE_REPLAY_PERIOD_MS 21u
#define SWITCH2_WAKE_REPLAY_MS 5000u

struct __attribute__((packed)) Switch2WakeRecord {
	uint32_t magic;
	uint8_t version;
	uint8_t pdu;
	uint8_t len;
	uint8_t payload[SWITCH2_WAKE_MAX_PAYLOAD];
	uint32_t checksum;
};

static Switch2WakeRecord g_wake;
static uint8_t g_blePacket[2 + SWITCH2_WAKE_MAX_PAYLOAD];
static bool g_wakeLearned;
static bool g_replayPending;
static bool g_replaying;
static unsigned long g_replayPendingMs;
static unsigned long g_replayStartedMs;
static unsigned long g_lastReplayMs;
static uint8_t g_scanChannel;

volatile uint8_t g_switch2ScanWindows;
volatile uint8_t g_switch2ScanPackets;
volatile uint8_t g_switch2ScanCrc;
volatile uint8_t g_switch2ScanNintendo;
volatile uint8_t g_switch2ScanPdu;
volatile uint8_t g_switch2ScanLen;

static void countSaturated(volatile uint8_t *counter)
{
	if (*counter != 0xff)
		(*counter)++;
}

static uint32_t wakeChecksum(const Switch2WakeRecord *wake)
{
	const uint8_t *bytes = (const uint8_t *)wake;
	uint32_t hash = 2166136261u;

	for (size_t i = 0; i < offsetof(Switch2WakeRecord, checksum); i++) {
		hash ^= bytes[i];
		hash *= 16777619u;
	}
	return hash;
}

static bool wakeRecordValid(const Switch2WakeRecord *wake)
{
	return wake->magic == SWITCH2_WAKE_MAGIC &&
	       wake->version == SWITCH2_WAKE_VERSION && wake->len >= 6 &&
	       wake->len <= SWITCH2_WAKE_MAX_PAYLOAD &&
	       wake->checksum == wakeChecksum(wake);
}

static void wakeSave()
{
	g_wake.checksum = wakeChecksum(&g_wake);
	InternalFS.remove(SWITCH2_WAKE_FILE);
	File file(InternalFS);

	if (!file.open(SWITCH2_WAKE_FILE, FILE_O_WRITE))
		return;
	file.write((uint8_t *)&g_wake, sizeof(g_wake));
	file.close();
}

static bool wakeLoad()
{
	File file(InternalFS);

	if (!file.open(SWITCH2_WAKE_FILE, FILE_O_READ))
		return false;
	int read = file.read((uint8_t *)&g_wake, sizeof(g_wake));
	file.close();
	return read == (int)sizeof(g_wake) && wakeRecordValid(&g_wake);
}

static uint8_t bleFrequency(uint8_t channel)
{
	if (channel == 37)
		return 2;
	if (channel == 38)
		return 26;
	return 80;
}

static void bleRadioConfig(uint8_t channel)
{
	NRF_RADIO->TASKS_DISABLE = 1;
	RWAIT_DISABLED();
	NRF_RADIO->EVENTS_DISABLED = 0;
	NRF_RADIO->MODE = (RADIO_MODE_MODE_Ble_1Mbit << RADIO_MODE_MODE_Pos);
	NRF_RADIO->FREQUENCY = bleFrequency(channel);
	NRF_RADIO->TXPOWER =
		(RADIO_TXPOWER_TXPOWER_Pos8dBm << RADIO_TXPOWER_TXPOWER_Pos);
#if defined(RADIO_MODECNF0_RU_Fast)
	NRF_RADIO->MODECNF0 = (RADIO_MODECNF0_RU_Fast << RADIO_MODECNF0_RU_Pos);
#endif
	NRF_RADIO->PCNF0 = (1u << RADIO_PCNF0_S0LEN_Pos) |
			   (8u << RADIO_PCNF0_LFLEN_Pos);
	NRF_RADIO->PCNF1 =
		((uint32_t)SWITCH2_WAKE_MAX_PAYLOAD << RADIO_PCNF1_MAXLEN_Pos) |
		(3u << RADIO_PCNF1_BALEN_Pos) | (1u << RADIO_PCNF1_WHITEEN_Pos);
	NRF_RADIO->BASE0 = 0x89BED600UL;
	NRF_RADIO->PREFIX0 = 0x8E;
	NRF_RADIO->TXADDRESS = 0;
	NRF_RADIO->RXADDRESSES = 1u;
	NRF_RADIO->CRCCNF = 3u | (1u << 8);
	NRF_RADIO->CRCPOLY = 0x100065BUL;
	NRF_RADIO->CRCINIT = 0x555555UL;
	NRF_RADIO->DATAWHITEIV = channel;
}

static bool isJoyCon2Wake(const uint8_t *packet)
{
	uint8_t pdu = packet[0];
	uint8_t len = packet[1];

	if ((pdu & 0x0f) != 0 || len > 37 || len < 20)
		return false;

	for (uint8_t pos = 6; pos < len;) {
		uint8_t adLen = packet[2 + pos];

		if (adLen == 0)
			break;
		if ((uint16_t)pos + adLen >= len)
			return false;
		const uint8_t *ad = &packet[2 + pos];
		if (adLen >= 13 && ad[1] == 0xff && ad[2] == 0x53 &&
		    ad[3] == 0x05 && ad[4] == 0x01 && ad[5] == 0x00 &&
		    ad[6] == 0x03 && ad[7] == 0x7e && ad[8] == 0x05) {
			countSaturated(&g_switch2ScanNintendo);
			return (ad[13] & 0x80) != 0;
		}
		pos += adLen + 1;
	}
	return false;
}

static bool wakeScanOnce(uint8_t channel)
{
	countSaturated(&g_switch2ScanWindows);
	bleRadioConfig(channel);
	uint32_t startedUs = micros();

	while ((uint32_t)(micros() - startedUs) < SWITCH2_WAKE_SCAN_US) {
		memset(g_blePacket, 0, sizeof(g_blePacket));
		NRF_RADIO->PACKETPTR = (uint32_t)g_blePacket;
		NRF_RADIO->SHORTS = RADIO_SHORTS_READY_START_Msk |
				    RADIO_SHORTS_END_DISABLE_Msk;
		NRF_RADIO->EVENTS_END = 0;
		NRF_RADIO->EVENTS_DISABLED = 0;
		NRF_RADIO->TASKS_RXEN = 1;
		while (!NRF_RADIO->EVENTS_END &&
		       (uint32_t)(micros() - startedUs) <
			       SWITCH2_WAKE_SCAN_US) {
		}
		if (!NRF_RADIO->EVENTS_END)
			break;
		countSaturated(&g_switch2ScanPackets);
		g_switch2ScanPdu = g_blePacket[0];
		g_switch2ScanLen = g_blePacket[1];
		RWAIT_DISABLED();
		if (NRF_RADIO->CRCSTATUS & 1)
			countSaturated(&g_switch2ScanCrc);
		if ((NRF_RADIO->CRCSTATUS & 1) && isJoyCon2Wake(g_blePacket)) {
			NRF_RADIO->EVENTS_END = 0;
			NRF_RADIO->EVENTS_DISABLED = 0;
			return true;
		}
	}
	if (!NRF_RADIO->EVENTS_DISABLED) {
		NRF_RADIO->TASKS_DISABLE = 1;
		RWAIT_DISABLED();
	}
	NRF_RADIO->EVENTS_END = 0;
	NRF_RADIO->EVENTS_DISABLED = 0;
	return false;
}

static void wakeLearn()
{
	g_wake.magic = SWITCH2_WAKE_MAGIC;
	g_wake.version = SWITCH2_WAKE_VERSION;
	g_wake.pdu = g_blePacket[0];
	g_wake.len = g_blePacket[1];
	memset(g_wake.payload, 0, sizeof(g_wake.payload));
	memcpy(g_wake.payload, g_blePacket + 2, g_wake.len);
	wakeSave();
	g_wakeLearned = true;
}

static void wakeTransmit(uint8_t channel)
{
	g_blePacket[0] = g_wake.pdu;
	g_blePacket[1] = g_wake.len;
	memcpy(g_blePacket + 2, g_wake.payload, g_wake.len);
	bleRadioConfig(channel);
	NRF_RADIO->PACKETPTR = (uint32_t)g_blePacket;
	NRF_RADIO->SHORTS = RADIO_SHORTS_READY_START_Msk |
			    RADIO_SHORTS_END_DISABLE_Msk;
	NRF_RADIO->EVENTS_DISABLED = 0;
	NRF_RADIO->TASKS_TXEN = 1;
	RWAIT_DISABLED();
	NRF_RADIO->EVENTS_DISABLED = 0;
}

void switch2WakeInit()
{
	g_wakeLearned = wakeLoad();
	g_scanChannel = 37;
}

void switch2WakeTrigger()
{
	if (!g_wakeLearned)
		return;
	g_replayPending = true;
	g_replaying = false;
	g_replayPendingMs = millis();
	g_lastReplayMs = 0;
}

void switch2WakeCancel()
{
	g_replayPending = false;
	g_replaying = false;
}

bool switch2WakeLearned()
{
	return g_wakeLearned;
}

void switch2WakeTask()
{
	unsigned long now = millis();

	if (g_replayPending) {
		if (now - g_replayPendingMs < SWITCH2_WAKE_REPLAY_DELAY_MS)
			return;
		g_replayPending = false;
		g_replaying = true;
		g_replayStartedMs = now;
	}

	if (g_replaying) {
		unsigned long elapsed = now - g_replayStartedMs;

		if (elapsed >= SWITCH2_WAKE_REPLAY_MS) {
			g_replaying = false;
			return;
		}
		if (g_lastReplayMs != 0 &&
		    now - g_lastReplayMs < SWITCH2_WAKE_REPLAY_PERIOD_MS)
			return;
		g_lastReplayMs = now;
		wakeTransmit(37);
		wakeTransmit(38);
		wakeTransmit(39);
		return;
	}

	if (g_wakeLearned || anySlotLinkUp())
		return;
	if (wakeScanOnce(g_scanChannel)) {
		wakeLearn();
		return;
	}
	g_scanChannel++;
	if (g_scanChannel > 39)
		g_scanChannel = 37;
}
