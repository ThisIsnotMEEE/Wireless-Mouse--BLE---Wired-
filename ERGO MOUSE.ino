// ESP32-S3 sensor mouse: Bluetooth (BLE HID) by default, wired USB HID while plugged into a host.
//
// Libraries needed (Library Manager / GitHub):
//   - NimBLE-Arduino
//   - ESP32-NimBLE-Mouse (wakwak-koba)  -> provides <BleMouse.h>
// Do NOT use the original T-vK ESP32-BLE-Mouse; it is Bluedroid based and clashes with newer cores.

#include "USB.h"
#include "USBHIDMouse.h"
#include <BleMouse.h>
#include <NimBLEDevice.h>

// ---- Pin map, taken from the PCB schematic (GPn on the ESP1 symbol = ESP32-S3 GPIOn) ----
// Optical sensor (OPT1)
#define PIN_SENSOR_SCLK  4    // OPT1 pin 4 SCLK   <- GP4
#define PIN_SENSOR_SDIO  5    // OPT1 pin 3 SDIO   <- GP5
#define PIN_SENSOR_MOT   6    // OPT1 pin 2 MOTION <- GP6 (wired, not used by this sketch)
#define PIN_SENSOR_NCS   7    // OPT1 pin 1 NCS    <- GP7 (chip select, driven LOW below)
// Buttons (all switch to GND, so INPUT_PULLUP / active LOW)
#define PIN_LEFT        12    // L_CLK
#define PIN_RIGHT        8    // R_CLK
#define PIN_MIDDLE       9    // M_CLK
#define PIN_FWD          2    // FWD_CLK (side button, forward)
#define PIN_BACK         3    // BCK_CLK (side button, back)
// Rotary encoder (common C = GND)
#define PIN_ENC_A       10    // ENC_2 -> encoder pin A
#define PIN_ENC_B       11    // ENC_1 -> encoder pin B

// HID button bit masks for the two side buttons (bit 3 = back, bit 4 = forward)
#define BTN_BACK_MASK  0x08
#define BTN_FWD_MASK   0x10

// Optional: a GPIO wired to VBUS through a divider (e.g. 100k/100k to get ~2.5V from 5V).
// With it, unplugging is noticed instantly. Without it (-1) unplug is detected via the USB
// suspend event, which arrives a few ms after the cable is pulled. Leave -1 if not wired.
#define PIN_VBUS_SENSE  -1

// ---- Sensor: PixArt PAW3212DB-TJDT, 3-wire SPI (NCS + SCLK + SDIO) ----
// Fixed resolution (no DPI button on this PCB). CPI = 38 * CPI_X/Y register value.
// 27 is the chip's power-on default = 1026 CPI. Valid range 16..63 (608..2394 CPI).
const uint8_t SENSOR_CPI_STEPS = 27;
const int     SENSOR_CPI       = SENSOR_CPI_STEPS * 38;
// true  = sensor never sleeps (lowest latency, highest battery drain: LED stays pulsing)
// false = chip default sleep modes (saves battery; first movement after idle can lag ~32 ms)
const bool    SENSOR_ALWAYS_RUN = true;
const int  DEBOUNCE_MS    = 15;

// ---- Rotary encoder (scroll wheel from the Fantech mouse) ----
const int  ENC_STEPS_PER_NOTCH = 4;
#define    ENC_DEBUG 0
const bool SCROLL_INVERT  = false;

const bool SWAP_XY  = false;
const bool INVERT_X = false;
const bool INVERT_Y = false;

// ---- Transport switching ----
const unsigned long TRANSPORT_SETTLE_MS = 300;  // USB state must be stable this long before switching
const unsigned long BLE_REPORT_MS       = 8;    // BLE connection intervals are ~7.5-15 ms; don't flood it
const unsigned long ADV_ENFORCE_MS      = 500;  // while wired, make sure BLE stays quiet

// PAW3212DB register map (datasheet section 16)
#define REG_PID1        0x00   // 0x30
#define REG_PID2        0x01   // reset value 0x02 (PID[3:0] / VID[3:0])
#define REG_MOTION      0x02   // bit7 = motion, bit4 = DY overflow, bit3 = DX overflow
#define REG_DX          0x03   // 8-bit two's complement, cleared on read
#define REG_DY          0x04
#define REG_OPMODE      0x05   // reset 0xB8
#define REG_WRITE_PROT  0x09   // 0x5A unlocks every register above 0x09, 0x00 locks
#define REG_CPI_X       0x0D   // reset 0x1B (27)
#define REG_CPI_Y       0x0E

#define WP_UNLOCK       0x5A
#define WP_LOCK         0x00
// Slp_Enh = 0, Slp2_Enh = 0, Wakeup = 1  -> stay in run mode (bits 7 and 5 keep their reset value)
#define OPMODE_ALWAYS_RUN 0xA1
#define OPMODE_SLEEP_BITS 0x18

const unsigned long LINK_CHECK_MS = 20;   // how often the sensor ID/config is verified

USBHIDMouse Mouse;
BleMouse    bleMouse("ESP32 Sensor Mouse", "Hijel", 100);

bool sensorOk = false;
unsigned long lastIdCheck = 0;

// ---- Transport state ----
volatile bool usbMounted   = false;   // set from USB events
volatile bool usbSuspended = false;
bool usbActive = false;               // true = wired transport in use, false = Bluetooth

// Motion is accumulated and flushed at the transport's own rate
int accDx = 0, accDy = 0, accWheel = 0;
unsigned long lastBleSend = 0;
unsigned long lastAdvCheck = 0;

void usbEvent(void *arg, esp_event_base_t base, int32_t id, void *data) {
    if (base != ARDUINO_USB_EVENTS) return;
    switch (id) {
        case ARDUINO_USB_STARTED_EVENT: usbMounted = true;  usbSuspended = false; break;
        case ARDUINO_USB_STOPPED_EVENT: usbMounted = false; break;
        case ARDUINO_USB_SUSPEND_EVENT: usbSuspended = true;  break;
        case ARDUINO_USB_RESUME_EVENT:  usbSuspended = false; break;
        default: break;
    }
}

// ---------------- Sensor ----------------

// NCS frames every transaction. The datasheet wants NCS low >= 1 us before the first SCLK
// edge (t_NCS-LEAD), >= 1 us after the last one (t_NCS-LAG) and high >= 2 us between
// transactions (t_NCS-HI). SCLK idles high. SCLK high/low are >= 250 ns, we use ~1 us.
static inline void ncsSelect() {
    digitalWrite(PIN_SENSOR_NCS, LOW);
    delayMicroseconds(2);
}

static inline void ncsDeselect() {
    delayMicroseconds(2);
    digitalWrite(PIN_SENSOR_NCS, HIGH);
    delayMicroseconds(3);
}

// Toggling NCS resets the serial port of the sensor, so this recovers from a glitched transfer.
void sensorResync() {
    digitalWrite(PIN_SENSOR_SCLK, HIGH);
    digitalWrite(PIN_SENSOR_NCS, HIGH);
    delay(2);
}

void sensorWrite(uint8_t addr, uint8_t data) {
    uint16_t frame = 0x8000 | ((uint16_t)(addr & 0x7F) << 8) | data;
    pinMode(PIN_SENSOR_SDIO, OUTPUT);
    ncsSelect();
    for (int i = 15; i >= 0; i--) {
        digitalWrite(PIN_SENSOR_SCLK, LOW);
        digitalWrite(PIN_SENSOR_SDIO, (frame >> i) & 1);   // host changes SDIO on the falling edge
        delayMicroseconds(1);
        digitalWrite(PIN_SENSOR_SCLK, HIGH);               // sensor samples on the rising edge
        delayMicroseconds(1);
    }
    ncsDeselect();
    digitalWrite(PIN_SENSOR_SDIO, HIGH);
}

uint8_t sensorRead(uint8_t addr) {
    addr &= 0x7F;                                          // MSB 0 = read
    pinMode(PIN_SENSOR_SDIO, OUTPUT);
    ncsSelect();
    for (int i = 7; i >= 0; i--) {
        digitalWrite(PIN_SENSOR_SCLK, LOW);
        digitalWrite(PIN_SENSOR_SDIO, (addr >> i) & 1);
        delayMicroseconds(1);
        digitalWrite(PIN_SENSOR_SCLK, HIGH);
        delayMicroseconds(1);
    }
    pinMode(PIN_SENSOR_SDIO, INPUT);                       // hand the bus to the sensor
    delayMicroseconds(2);

    uint8_t value = 0;
    for (int i = 7; i >= 0; i--) {
        digitalWrite(PIN_SENSOR_SCLK, LOW);                // sensor updates SDIO on the falling edge
        delayMicroseconds(1);
        value = (value << 1) | (digitalRead(PIN_SENSOR_SDIO) & 1);
        digitalWrite(PIN_SENSOR_SCLK, HIGH);
        delayMicroseconds(1);
    }
    ncsDeselect();
    pinMode(PIN_SENSOR_SDIO, OUTPUT);
    digitalWrite(PIN_SENSOR_SDIO, HIGH);
    return value;
}

// Product_ID1 is always 0x30. Product_ID2 (0x02 on current silicon) is only logged, not
// required, so a different version nibble can't lock the mouse out.
bool sensorCheckId() {
    return sensorRead(REG_PID1) == 0x30;
}

// High-voltage segment + 3-wire SPI (our hardware: VDD = 3.3 V) needs no start-up settings.
// CPI lives above 0x09, so write-protect has to be lifted around the write.
void sensorConfigure() {
    sensorWrite(REG_WRITE_PROT, WP_UNLOCK);
    sensorWrite(REG_CPI_X, SENSOR_CPI_STEPS);
    sensorWrite(REG_CPI_Y, SENSOR_CPI_STEPS);
    sensorWrite(REG_WRITE_PROT, WP_LOCK);
    if (SENSOR_ALWAYS_RUN) sensorWrite(REG_OPMODE, OPMODE_ALWAYS_RUN);
}

// True while the sensor still holds our settings (a brown-out or reset puts the defaults back)
bool sensorConfigOk() {
    if (sensorRead(REG_CPI_X) != SENSOR_CPI_STEPS) return false;
    if (sensorRead(REG_CPI_Y) != SENSOR_CPI_STEPS) return false;
    if (SENSOR_ALWAYS_RUN && (sensorRead(REG_OPMODE) & OPMODE_SLEEP_BITS) != 0) return false;
    return true;
}

struct Button {
    uint8_t pin;
    bool stable = false;
    bool lastRaw = false;
    unsigned long changedAt = 0;
    void begin(uint8_t p) { pin = p; pinMode(pin, INPUT_PULLUP); }
    bool update() {
        bool raw = (digitalRead(pin) == LOW);
        if (raw != lastRaw) { lastRaw = raw; changedAt = millis(); }
        if (raw != stable && millis() - changedAt >= DEBOUNCE_MS) {
            stable = raw;
            return true;
        }
        return false;
    }
};

Button btnLeft, btnRight, btnMid, btnFwd, btnBack;

volatile int encCount = 0;
volatile long encTotal = 0;
volatile uint8_t encState = 0;

void IRAM_ATTR encISR() {
    static const int8_t table[16] = {
         0, -1,  1,  0,
         1,  0,  0, -1,
        -1,  0,  0,  1,
         0,  1, -1,  0
    };
    encState = ((encState << 2) | (digitalRead(PIN_ENC_A) << 1) | digitalRead(PIN_ENC_B)) & 0x0F;
    encCount += table[encState];
#if ENC_DEBUG
    encTotal += table[encState];
#endif
}

// ---------------- Transport layer ----------------

void setButton(uint8_t mask, bool pressed) {
    if (usbActive) {
        pressed ? Mouse.press(mask) : Mouse.release(mask);
    } else if (bleMouse.isConnected()) {
        pressed ? bleMouse.press(mask) : bleMouse.release(mask);
    }
}

void releaseAllOn(bool usb) {
    if (usb) {
        Mouse.release(MOUSE_LEFT);
        Mouse.release(MOUSE_RIGHT);
        Mouse.release(MOUSE_MIDDLE);
        Mouse.release(BTN_BACK_MASK);
        Mouse.release(BTN_FWD_MASK);
    } else if (bleMouse.isConnected()) {
        bleMouse.release(MOUSE_LEFT);
        bleMouse.release(MOUSE_RIGHT);
        bleMouse.release(MOUSE_MIDDLE);
        bleMouse.release(BTN_BACK_MASK);
        bleMouse.release(BTN_FWD_MASK);
    }
}

void bleDisconnectAll() {
    NimBLEServer *server = NimBLEDevice::getServer();
    if (!server) return;
    std::vector<uint16_t> peers = server->getPeerDevices();
    for (uint16_t id : peers) server->disconnect(id);
}

void bleSetActive(bool on) {
    if (on) {
        NimBLEDevice::startAdvertising();
    } else {
        NimBLEDevice::stopAdvertising();
        bleDisconnectAll();
    }
}

// True when a USB host has enumerated us and is not suspended
bool usbWanted() {
    bool ok = usbMounted && !usbSuspended;
#if PIN_VBUS_SENSE >= 0
    ok = ok && (digitalRead(PIN_VBUS_SENSE) == HIGH);
#endif
    return ok;
}

void switchTransport(bool toUsb) {
    releaseAllOn(!toUsb);          // don't leave a button stuck on the transport we're leaving
    accDx = accDy = accWheel = 0;
    usbActive = toUsb;
    bleSetActive(!toUsb);
    Serial.println(toUsb ? "Transport: USB (wired)" : "Transport: Bluetooth");
}

void updateTransport() {
    static bool candidate = false;
    static unsigned long candSince = 0;

    bool want = usbWanted();
    if (want != candidate) { candidate = want; candSince = millis(); }
    if (candidate != usbActive && millis() - candSince >= TRANSPORT_SETTLE_MS) {
        switchTransport(candidate);
    }

    // While wired, keep BLE silent even if the library restarts advertising on disconnect
    if (usbActive && millis() - lastAdvCheck >= ADV_ENFORCE_MS) {
        lastAdvCheck = millis();
        NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
        if (adv && adv->isAdvertising()) NimBLEDevice::stopAdvertising();
        bleDisconnectAll();
    }
}

void flushMotion() {
    if (!(accDx || accDy || accWheel)) return;

    if (usbActive) {
        while (accDx || accDy || accWheel) {
            int sx = constrain(accDx, -127, 127);
            int sy = constrain(accDy, -127, 127);
            int sw = constrain(accWheel, -127, 127);
            Mouse.move(sx, sy, sw);
            accDx -= sx; accDy -= sy; accWheel -= sw;
        }
    } else if (bleMouse.isConnected()) {
        if (millis() - lastBleSend < BLE_REPORT_MS) return;   // keep accumulating
        lastBleSend = millis();
        while (accDx || accDy || accWheel) {
            int sx = constrain(accDx, -127, 127);
            int sy = constrain(accDy, -127, 127);
            int sw = constrain(accWheel, -127, 127);
            bleMouse.move(sx, sy, sw);
            accDx -= sx; accDy -= sy; accWheel -= sw;
        }
    } else {
        accDx = accDy = accWheel = 0;   // nobody connected: drop it
    }
}

// ---------------- Arduino ----------------

void setup() {
    // Datasheet: NCS must be forced low during sensor power-up and for >= 1 ms after VDD is stable.
    pinMode(PIN_SENSOR_NCS, OUTPUT);
    digitalWrite(PIN_SENSOR_NCS, LOW);

    Serial.begin(115200);

    btnLeft.begin(PIN_LEFT);
    btnRight.begin(PIN_RIGHT);
    btnMid.begin(PIN_MIDDLE);
    btnFwd.begin(PIN_FWD);
    btnBack.begin(PIN_BACK);
    pinMode(PIN_SENSOR_MOT, INPUT);          // MOTION is an active-low output; not used by this sketch
#if PIN_VBUS_SENSE >= 0
    pinMode(PIN_VBUS_SENSE, INPUT);
#endif

    pinMode(PIN_ENC_A, INPUT_PULLUP);
    pinMode(PIN_ENC_B, INPUT_PULLUP);
    encState = ((digitalRead(PIN_ENC_A) << 1) | digitalRead(PIN_ENC_B));
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), encISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), encISR, CHANGE);

    pinMode(PIN_SENSOR_SCLK, OUTPUT);
    digitalWrite(PIN_SENSOR_SCLK, HIGH);
    pinMode(PIN_SENSOR_SDIO, OUTPUT);
    digitalWrite(PIN_SENSOR_SDIO, HIGH);
    delay(60);                                // NCS has been low for the whole power-up
    for (int attempt = 0; attempt < 5 && !sensorOk; attempt++) {
        sensorResync();                       // NCS high = SPI idle / reset
        sensorOk = sensorCheckId();
    }
    Serial.print("Sensor ID check: ");
    Serial.println(sensorOk ? "OK (PAW3212, PID1 0x30)" : "FAILED - check wiring / power / NCS");

    if (sensorOk) {
        Serial.print("Product_ID2: 0x");
        Serial.println(sensorRead(REG_PID2), HEX);
        sensorConfigure();
        Serial.print("CPI: ");
        Serial.print(SENSOR_CPI);
        Serial.println(sensorConfigOk() ? " (verified)" : " (READBACK MISMATCH)");
    }

    // Bluetooth is the default transport: start it first and advertise
    bleMouse.begin();

    // USB HID is always registered; it only becomes the active transport once a host enumerates us
    USB.productName("ESP32 Sensor Mouse");
    USB.manufacturerName("Hijel");
    USB.onEvent(usbEvent);
    Mouse.begin();
    USB.begin();

    Serial.println("INIT DONE (Bluetooth default)");
}

void loop() {
    updateTransport();

    if (btnLeft.update())  setButton(MOUSE_LEFT,   btnLeft.stable);
    if (btnRight.update()) setButton(MOUSE_RIGHT,  btnRight.stable);
    if (btnMid.update())   setButton(MOUSE_MIDDLE, btnMid.stable);
    if (btnBack.update())  setButton(BTN_BACK_MASK, btnBack.stable);
    if (btnFwd.update())   setButton(BTN_FWD_MASK,  btnFwd.stable);

    int dx = 0, dy = 0;
    if (sensorOk) {
        bool linkGood = true;

        if (millis() - lastIdCheck >= LINK_CHECK_MS) {
            lastIdCheck = millis();
            if (!(sensorCheckId() && sensorConfigOk())) {
                sensorResync();
                sensorConfigure();
                Serial.println("Sensor resync");
                linkGood = false;
            }
        }

        if (linkGood) {
            uint8_t status = sensorRead(REG_MOTION);   // must be read before Delta_X/Y
            if (status == 0xFF) {                      // SDIO floating high: no sensor answered
                sensorResync();
            } else if (status & 0x80) {                // bit 7 = motion since last report
                dx = (int8_t)sensorRead(REG_DX);
                dy = (int8_t)sensorRead(REG_DY);
            }
        }

        if (SWAP_XY) { int t = dx; dx = dy; dy = t; }
        if (INVERT_X) dx = -dx;
        if (INVERT_Y) dy = -dy;
    }

#if ENC_DEBUG
    static long shownTotal = 0;
    if (encTotal != shownTotal) {
        Serial.print("ENC steps total: ");
        Serial.print((int)encTotal);
        Serial.print("  (change ");
        Serial.print((int)(encTotal - shownTotal));
        Serial.println(")");
        shownTotal = encTotal;
    }
#endif

    noInterrupts();
    int notches = encCount / ENC_STEPS_PER_NOTCH;
    encCount -= notches * ENC_STEPS_PER_NOTCH;
    interrupts();
    int wheel = SCROLL_INVERT ? -notches : notches;

    accDx += dx;
    accDy += dy;
    accWheel += wheel;
    flushMotion();

    delay(1);
}
