#include "targets.h"

#include "common.h"
#include "device.h"
#include "msp.h"
#include "msptypes.h"
#include "CRSFHandset.h"
#include "config.h"
#include "logging.h"
#include "MAVLink.h"

#define BACKPACK_TIMEOUT 20    // How often to check for backpack commands

extern char backpackVersion[];
extern bool headTrackingEnabled;

bool TxBackpackWiFiReadyToSend = false;
bool VRxBackpackWiFiReadyToSend = false;
bool HTEnableFlagReadyToSend = false;
bool BackpackTelemReadyToSend = false;

bool lastRecordingState = false;

#if defined(GPIO_PIN_BACKPACK_EN)

#ifndef PASSTHROUGH_BAUD
#define PASSTHROUGH_BAUD BACKPACK_LOGGING_BAUD
#endif

#define GPIO_PIN_BOOT0 0

#include "CRSF.h"
#include "hwTimer.h"

[[noreturn]] void startPassthrough(const bool useUSB = false)
{
    // stop everything
    devicesStop();
    Radio.End();
    hwTimer::stop();
    handset->End();

    Stream *uplink = &CRSFHandset::Port;

    uint32_t baud = PASSTHROUGH_BAUD == -1 ? BACKPACK_LOGGING_BAUD : PASSTHROUGH_BAUD;
    // get ready for passthrough
    if (GPIO_PIN_RCSIGNAL_RX == GPIO_PIN_RCSIGNAL_TX)
    {
        #if defined(PLATFORM_ESP32_S3)
        // if UART0 is connected to the backpack then use the USB for the uplink
        if (useUSB)
        {
            uplink = &Serial;
            Serial.setTxBufferSize(1024);
            Serial.setRxBufferSize(16384);
        }
        else
        {
            CRSFHandset::Port.begin(baud, SERIAL_8N1, 44, 43);  // pins are configured as 44 and 43
            CRSFHandset::Port.setTxBufferSize(1024);
            CRSFHandset::Port.setRxBufferSize(16384);
        }
        #else
        CRSFHandset::Port.begin(baud, SERIAL_8N1, 3, 1);  // default pin configuration 3 and 1
        CRSFHandset::Port.setTxBufferSize(1024);
        CRSFHandset::Port.setRxBufferSize(16384);
        #endif
    }
    else
    {
        CRSFHandset::Port.begin(baud, SERIAL_8N1, GPIO_PIN_RCSIGNAL_RX, GPIO_PIN_RCSIGNAL_TX);
        CRSFHandset::Port.setTxBufferSize(1024);
        CRSFHandset::Port.setRxBufferSize(16384);
    }
    disableLoopWDT();

    const auto backpack = (HardwareSerial*)TxBackpack;
    if (baud != BACKPACK_LOGGING_BAUD)
    {
        backpack->begin(PASSTHROUGH_BAUD, SERIAL_8N1, GPIO_PIN_DEBUG_RX, GPIO_PIN_DEBUG_TX);
    }
    backpack->setRxBufferSize(1024);
    backpack->setTxBufferSize(16384);

    // reset ESP8285 into bootloader mode
    digitalWrite(GPIO_PIN_BACKPACK_BOOT, HIGH);
    delay(100);
    digitalWrite(GPIO_PIN_BACKPACK_EN, LOW);
    delay(100);
    digitalWrite(GPIO_PIN_BACKPACK_EN, HIGH);
    delay(50);

    uplink->flush();
    backpack->flush();

    uint8_t buf[64];
    while (backpack->available())
    {
        backpack->readBytes(buf, sizeof(buf));
    }

    // go hard!
    for (;;)
    {
        int available_bytes = uplink->available();
        if (available_bytes > sizeof(buf))
            available_bytes = sizeof(buf);
        auto bytes_read = uplink->readBytes(buf, available_bytes);
        backpack->write(buf, bytes_read);

        available_bytes = backpack->available();
        if (available_bytes > sizeof(buf))
            available_bytes = sizeof(buf);
        bytes_read = backpack->readBytes(buf, available_bytes);
        uplink->write(buf, bytes_read);
    }
}
#endif

#if defined(GPIO_PIN_BACKPACK_EN)

static int debouncedRead(int pin) {
    static const uint8_t min_matches = 100;

    static int last_state = -1;
    static uint8_t matches = 0;

    int current_state;

    current_state = digitalRead(pin);
    if (current_state == last_state) {
        matches = min(min_matches, (uint8_t)(matches + 1));
    } else {
        // We are bouncing. Reset the match counter.
        matches = 0;
        DBGLN("Bouncing!, current state: %d, last_state: %d, matches: %d", current_state, last_state, matches);
    }

    if (matches == min_matches) {
        // We have a stable state and report it.
        return current_state;
    }

    last_state = current_state;

    // We don't have a definitive state we could report.
    return -1;
}
#endif

void checkBackpackUpdate()
{
#if defined(GPIO_PIN_BACKPACK_EN)
    if (GPIO_PIN_BACKPACK_EN != UNDEF_PIN)
    {
        if (debouncedRead(GPIO_PIN_BOOT0) == 0)
        {
            startPassthrough();
        }
    }
#if defined(PLATFORM_ESP32_S3)
    // Start passthrough mode if an Espressif resync packet is detected on the USB port
    static const uint8_t resync[] = {
        0xc0,0x00,0x08,0x24,0x00,0x00,0x00,0x00,0x00,0x07,0x07,0x12,0x20,0x55,0x55,0x55,0x55,
        0x55,0x55,0x55,0x55,0x55,0x55,0x55,0x55,0x55,0x55,0x55,0x55,0x55,0x55, 0x55,0x55,
        0x55,0x55,0x55,0x55,0x55,0x55,0x55,0x55,0x55,0x55,0x55,0x55,0xc0
    };
    static int resync_pos = 0;
    while(Serial.available())
    {
        int byte = Serial.read();
        if (byte == resync[resync_pos])
        {
            resync_pos++;
            if (resync_pos == sizeof(resync)) startPassthrough(true);
        }
        else
        {
            resync_pos = 0;
        }
    }
#endif
#endif
}

static void BackpackWiFiToMSPOut(uint16_t command)
{
    mspPacket_t packet;
    packet.reset();
    packet.makeCommand();
    packet.function = command;
    packet.addByte(0);

    MSP::sendPacket(&packet, TxBackpack); // send to tx-backpack as MSP
}

static void BackpackHTFlagToMSPOut(uint8_t arg)
{
    mspPacket_t packet;
    packet.reset();
    packet.makeCommand();
    packet.function = MSP_ELRS_BACKPACK_SET_HEAD_TRACKING;
    packet.addByte(arg);

    MSP::sendPacket(&packet, TxBackpack); // send to tx-backpack as MSP
}

void BackpackBinding()
{
    mspPacket_t packet;
    packet.reset();
    packet.makeCommand();
    packet.function = MSP_ELRS_BIND;
    for (unsigned b=0; b<UID_LEN; ++b)
        packet.addByte(UID[b]);

    MSP::sendPacket(&packet, TxBackpack); // send to tx-backpack as MSP
}

void sendTimeToBackpack(const uint8_t *timeData)
{
    if (config.GetBackpackDisable())
    {
        return;
    }

    mspPacket_t packet;
    packet.reset();
    packet.makeCommand();
    packet.function = MSP_ELRS_BACKPACK_SET_RTC;
    for (uint8_t i = 0; i < 6; ++i)
    {
        packet.addByte(timeData[i]);
    }

    MSP::sendPacket(&packet, TxBackpack); // send to tx-backpack as MSP
}

uint8_t GetDvrDelaySeconds(uint8_t index)
{
    constexpr uint8_t delays[] = {0, 5, 15, 30, 45, 60, 120};
    return delays[index >= sizeof(delays) ? 0 : index];
}

// DOOM controller for the HDZero goggle DOOM port: while the enable AUX is
// high, sticks and switches are encoded as a button mask and tunnelled to
// the goggles as MSP_ELRS_SET_OSD subcommand 0xD0 (which the stock VRx
// backpack forwards verbatim). Set to 0 to compile the feature out.
#define DOOM_INPUT_ENABLE_AUX 10
// Weapon selector: this AUX carries a multi-position switch (e.g. the
// RadioMaster 6-position button); its position is quantized into a 3-bit
// weapon-slot field in mask bits 11-13. Set to 0 to disable.
#define DOOM_WEAPON_AUX 7

#if defined(USE_TX_BACKPACK) && DOOM_INPUT_ENABLE_AUX > 0
static int8_t DoomAxis(unsigned ch)
{
    int v = ((int)ChannelData[ch] - CRSF_CHANNEL_VALUE_MID) * 127 /
            ((CRSF_CHANNEL_VALUE_MAX - CRSF_CHANNEL_VALUE_MIN) / 2);
    if (v > 127)
        v = 127;
    if (v < -127)
        v = -127;
    return (int8_t)v;
}

static void DoomMaskToMSPOut(uint16_t mask, int8_t turn, int8_t pitchv)
{
    mspPacket_t packet;
    packet.reset();
    packet.makeCommand();
    packet.function = MSP_ELRS_SET_OSD;
    packet.addByte(0xD0);
    packet.addByte(mask & 0xFF);
    packet.addByte(mask >> 8);
    packet.addByte((uint8_t)turn);   // analog turn (aileron)
    packet.addByte((uint8_t)pitchv); // analog look (elevator), positional

    MSP::sendPacket(&packet, TxBackpack); // send to tx-backpack as MSP
}

static void DoomInputToMSPOut()
{
    static uint16_t lastMask = 0;
    static int8_t lastTurn = 0, lastPitch = 0;
    static bool lastEnabled = false;
    static uint32_t lastSendMs = 0;

    const bool enabled = CRSF_to_BIT(ChannelData[DOOM_INPUT_ENABLE_AUX + 3]);
    if (!enabled)
    {
        if (lastEnabled)
        {
            // leaving doom mode: release everything
            lastEnabled = false;
            lastMask = 0;
            lastTurn = lastPitch = 0;
            DoomMaskToMSPOut(0, 0, 0);
        }
        return;
    }
    lastEnabled = true;

    // ~25% stick deflection
    constexpr uint16_t HI = CRSF_CHANNEL_VALUE_MID + 410;
    constexpr uint16_t LO = CRSF_CHANNEL_VALUE_MID - 410;

    // Mode 2 FPV-style: right stick turns and looks, left stick strafes,
    // throttle is a walk-speed lever (up = forward, down = back, mid = stop)
    uint16_t mask = 0;
    if (ChannelData[2] > HI) // throttle
        mask |= 0x0001;      // forward
    else if (ChannelData[2] < LO)
        mask |= 0x0002;      // back
    if (ChannelData[0] < LO) // aileron
        mask |= 0x0004;      // turn left
    else if (ChannelData[0] > HI)
        mask |= 0x0008;      // turn right
    if (ChannelData[1] > HI) // elevator
        mask |= 0x4000;      // look up (QUAKE/MINECRAFT)
    else if (ChannelData[1] < LO)
        mask |= 0x8000;      // look down
    if (CRSF_to_BIT(ChannelData[5])) // AUX2
        mask |= 0x0010;              // fire
    if (CRSF_to_BIT(ChannelData[6])) // AUX3
        mask |= 0x0020;              // use / open doors
    if (CRSF_to_BIT(ChannelData[7])) // AUX4
        mask |= 0x0040;              // Enter (Doom menus)
    if (CRSF_to_BIT(ChannelData[8])) // AUX5
        mask |= 0x0080;              // Escape
    if (CRSF_to_BIT(ChannelData[9])) // AUX6
        mask |= 0x0400;              // Y (confirm quit and other y/n prompts)
    if (ChannelData[3] < LO) // rudder
        mask |= 0x0100;      // strafe left
    else if (ChannelData[3] > HI)
        mask |= 0x0200;      // strafe right

#if DOOM_WEAPON_AUX > 0
    // quantize the weapon switch into slots 1..6 (bits 11-13)
    int wv = ChannelData[DOOM_WEAPON_AUX + 3];
    int slot = 1 + ((wv - CRSF_CHANNEL_VALUE_MIN) * 6) /
                       (CRSF_CHANNEL_VALUE_MAX - CRSF_CHANNEL_VALUE_MIN + 1);
    if (slot < 1)
        slot = 1;
    if (slot > 6)
        slot = 6;
    mask |= (uint16_t)slot << 11;
#endif

    const int8_t turn = DoomAxis(0);  // aileron: proportional turn
    const int8_t pitchv = DoomAxis(1); // elevator: positional look

    // send changes rate-limited to 50Hz, steady state re-sent at 4Hz
    const uint32_t now = millis();
    const bool changed = mask != lastMask ||
                         abs(turn - lastTurn) > 2 || abs(pitchv - lastPitch) > 2;
    if (!changed && now - lastSendMs < 250)
        return;
    if (changed && now - lastSendMs < 20)
        return;

    lastMask = mask;
    lastTurn = turn;
    lastPitch = pitchv;
    lastSendMs = now;
    DoomMaskToMSPOut(mask, turn, pitchv);
}
#endif // USE_TX_BACKPACK && DOOM_INPUT_ENABLE_AUX

static void AuxStateToMSPOut()
{
#if defined(USE_TX_BACKPACK)
#if DOOM_INPUT_ENABLE_AUX > 0
    DoomInputToMSPOut();
#endif
    if (config.GetDvrAux() == 0)
    {
        // DVR AUX control is off
        return;
    }

    const uint8_t auxNumber = (config.GetDvrAux() - 1) / 2 + 4;
    const uint8_t auxInverted = (config.GetDvrAux() + 1) % 2;

    const bool recordingState = CRSF_to_BIT(ChannelData[auxNumber]) ^ auxInverted;

    if (recordingState == lastRecordingState)
    {
        // Channel state has not changed since we last checked
        return;
    }
    lastRecordingState = recordingState;

    const uint16_t delay = GetDvrDelaySeconds(recordingState ? config.GetDvrStartDelay() : config.GetDvrStopDelay());

    mspPacket_t packet;
    packet.reset();
    packet.makeCommand();
    packet.function = MSP_ELRS_BACKPACK_SET_RECORDING_STATE;
    packet.addByte(recordingState);
    packet.addByte(delay & 0xFF); // delay byte 1
    packet.addByte(delay >> 8); // delay byte 2

    MSP::sendPacket(&packet, TxBackpack); // send to tx-backpack as MSP
#endif // USE_TX_BACKPACK
}

void sendCRSFTelemetryToBackpack(uint8_t *data)
{
    if (config.GetBackpackTlmMode() == BACKPACK_TELEM_MODE_OFF)
    {
        // Backpack telem is off
        return;
    }

    if (config.GetLinkMode() == TX_MAVLINK_MODE)
    {
        // Tx is in MAVLink mode, don't forward CRSF telemetry
        return;
    }

    mspPacket_t packet;
    packet.reset();
    packet.makeCommand();
    packet.function = MSP_ELRS_BACKPACK_CRSF_TLM;

    uint8_t size = CRSF_FRAME_SIZE(data[CRSF_TELEMETRY_LENGTH_INDEX]);
    if (size > CRSF_MAX_PACKET_LEN)
    {
        ERRLN("CRSF frame exceeds max length");
        return;
    }

    for (uint8_t i = 0; i < size; ++i)
    {
      packet.addByte(data[i]);
    }

    MSP::sendPacket(&packet, TxBackpack); // send to tx-backpack as MSP
}

void sendMAVLinkTelemetryToBackpack(uint8_t *data)
{
    if (config.GetBackpackTlmMode() == BACKPACK_TELEM_MODE_OFF)
    {
        // Backpack telem is off
        return;
    }

    uint8_t count = data[1];
    TxBackpack->write(data + CRSF_FRAME_NOT_COUNTED_BYTES, count);
}

void sendConfigToBackpack()
{
    // Send any config values to the tx-backpack, as one key/value pair per MSP msg
    mspPacket_t packet;
    packet.reset();
    packet.makeCommand();
    packet.function = MSP_ELRS_BACKPACK_CONFIG;
    packet.addByte(MSP_ELRS_BACKPACK_CONFIG_TLM_MODE); // Backpack tlm mode
    packet.addByte(config.GetBackpackTlmMode());
    MSP::sendPacket(&packet, TxBackpack); // send to tx-backpack as MSP
}

static void initialize()
{
#if defined(GPIO_PIN_BACKPACK_EN)
    if (GPIO_PIN_BACKPACK_EN != UNDEF_PIN)
    {
        pinMode(GPIO_PIN_BOOT0, INPUT); // setup so we can detect pinchange for passthrough mode
        pinMode(GPIO_PIN_BACKPACK_BOOT, OUTPUT);
        pinMode(GPIO_PIN_BACKPACK_EN, OUTPUT);
        // Shut down the backpack via EN pin and hold it there until the first event()
        digitalWrite(GPIO_PIN_BACKPACK_EN, LOW);   // enable low
        digitalWrite(GPIO_PIN_BACKPACK_BOOT, LOW); // bootloader pin high
        delay(20);
        // Rely on event() to boot
    }
#endif
    handset->setRCDataCallback(AuxStateToMSPOut);
}

static int start()
{
    if (OPT_USE_TX_BACKPACK)
    {
        return DURATION_IMMEDIATELY;
    }
    return DURATION_NEVER;
}

static int timeout()
{
    static uint8_t versionRequestTries = 0;
    static uint32_t lastVersionTryTime = 0;

    if (InBindingMode)
    {
        BackpackBinding();
        return 1000;        // don't check for another second so we don't spam too hard :-)
    }

    if (versionRequestTries < 10 && strlen(backpackVersion) == 0 && (lastVersionTryTime == 0 || millis() - lastVersionTryTime > 1000)) {
        lastVersionTryTime = millis();
        versionRequestTries++;
        mspPacket_t out;
        out.reset();
        out.makeCommand();
        out.function = MSP_ELRS_GET_BACKPACK_VERSION;
        MSP::sendPacket(&out, TxBackpack);
        DBGLN("Sending get backpack version command");
    }

    if (TxBackpackWiFiReadyToSend && connectionState < MODE_STATES)
    {
        TxBackpackWiFiReadyToSend = false;
        BackpackWiFiToMSPOut(MSP_ELRS_SET_TX_BACKPACK_WIFI_MODE);
    }

    if (VRxBackpackWiFiReadyToSend && connectionState < MODE_STATES)
    {
        VRxBackpackWiFiReadyToSend = false;
        BackpackWiFiToMSPOut(MSP_ELRS_SET_VRX_BACKPACK_WIFI_MODE);
    }

    if (HTEnableFlagReadyToSend && connectionState < MODE_STATES)
    {
        HTEnableFlagReadyToSend = false;
        BackpackHTFlagToMSPOut(headTrackingEnabled);
    }

    if (BackpackTelemReadyToSend && connectionState < MODE_STATES)
    {
        BackpackTelemReadyToSend = false;
        sendConfigToBackpack();
    }

    return BACKPACK_TIMEOUT;
}

static int event()
{
#if defined(GPIO_PIN_BACKPACK_EN)
    if (OPT_USE_TX_BACKPACK && GPIO_PIN_BACKPACK_EN != UNDEF_PIN)
    {
        // EN should be HIGH to be active
        digitalWrite(GPIO_PIN_BACKPACK_EN, config.GetBackpackDisable() ? LOW : HIGH);
    }
#endif

    return DURATION_IGNORE;
}

device_t Backpack_device = {
    .initialize = initialize,
    .start = start,
    .event = event,
    .timeout = timeout
};
