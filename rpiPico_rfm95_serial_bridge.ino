// ═══════════════════════════════════════════════════════
//  LoRa RTCM Bridge – RPi Pico + RFM95W
//  Serial  = USB → Debug
//  Serial2 = UART2 (GP8/GP9) → RTCM Gerät
// ═══════════════════════════════════════════════════════

/*
                    ┌─────────────────┐
               GP0  │ 1            40 │ VBUS
               GP1  │ 2            39 │ VSYS
               GND  │ 3            38 │ GND
               GP2  │ 4            37 │ 3V3_EN
               GP3  │ 5            36 │ 3V3  ←── RFM95 VCC
               GP4  │ 6            35 │ ADC_VREF
               GP5  │ 7            34 │ GP28
               GND  │ 8            33 │ GND
               GP6  │ 9            32 │ GP27
               GP7  │ 10           31 │ GP26
  UART2 TX2 ←─ GP8  │ 11           30 │ RUN
  UART2 RX2 ─→ GP9  │ 12           29 │ GP22
               GND  │ 13           28 │ GND
               GP10 │ 14           27 │ GP21 ←── RFM95 DIO0
               GP11 │ 15           26 │ GP20 ←── RFM95 RST
               GP12 │ 16           25 │ GP19 ←── RFM95 MOSI
               GP13 │ 17           24 │ GP18 ←── RFM95 SCK
               GND  │ 18           23 │ GND  ←── RFM95 GND
               GP14 │ 19           22 │ GP17 ←── RFM95 CS   ←──→ 
               GP15 │ 20           21 │ GP16 ←── RFM95 MISO
                    └─────────────────┘

RFM95W          RPi Pico        Pico GPIO
─────────────────────────────────────────
VCC         →   3V3 (Pin 36)
GND         →   GND (Pin 23)
SCK         →   Pin 24          GP18  (SPI0)
MISO        →   Pin 21          GP16  (SPI0)
MOSI        →   Pin 25          GP19  (SPI0)
NSS (CS)    →   Pin 22          GP17  (SPI0, direkt neben SCK)
DIO0        →   Pin 27          GP21
RST         →   Pin 26          GP20

── RTCM Gerät (u-blox / UM982) ──────────
RTCM TX     →   Pin 12          GP8   (UART2 RX2)
RTCM RX     ←   Pin 11          GP9   (UART2 TX2)
GND         →   Pin 13          GND

*/

#include <SPI.h>

// ── Pins ────────────────────────────────────────────────
#define CS_PIN   17
#define RST_PIN  20
#define DIO0_PIN 21

#define TX2 8
#define RX2 9

// ── SX1276 Register ─────────────────────────────────────
#define REG_FIFO          0x00
#define REG_OP_MODE       0x01
#define REG_FRF_MSB       0x06
#define REG_FRF_MID       0x07
#define REG_FRF_LSB       0x08
#define REG_PA_CONFIG     0x09
#define REG_FIFO_ADDR_PTR 0x0D
#define REG_FIFO_TX_BASE  0x0E
#define REG_FIFO_RX_BASE  0x0F
#define REG_FIFO_RX_CURR  0x10
#define REG_IRQ_FLAGS     0x12
#define REG_RX_NB_BYTES   0x13
#define REG_MODEM_CFG1    0x1D
#define REG_MODEM_CFG2    0x1E
#define REG_PAYLOAD_LEN   0x22
#define REG_MODEM_CFG3    0x26
#define REG_SYNC_WORD     0x39
#define REG_PA_DAC        0x4D

#define MODE_SLEEP   0x80
#define MODE_STDBY   0x81
#define MODE_TX      0x83
#define MODE_RX_CONT 0x85

static SPISettings spi_cfg(8000000, MSBFIRST, SPI_MODE0);

// ── SPI-Helfer ───────────────────────────────────────────
static void writeReg(uint8_t reg, uint8_t val) {
  SPI.beginTransaction(spi_cfg);
  digitalWrite(CS_PIN, LOW);
  SPI.transfer(reg | 0x80);
  SPI.transfer(val);
  digitalWrite(CS_PIN, HIGH);
  SPI.endTransaction();
}

static uint8_t readReg(uint8_t reg) {
  SPI.beginTransaction(spi_cfg);
  digitalWrite(CS_PIN, LOW);
  SPI.transfer(reg & 0x7F);
  uint8_t v = SPI.transfer(0x00);
  digitalWrite(CS_PIN, HIGH);
  SPI.endTransaction();
  return v;
}

// ── Init ─────────────────────────────────────────────────
void lora_init() {
  pinMode(CS_PIN,  OUTPUT); digitalWrite(CS_PIN, HIGH);
  pinMode(RST_PIN, OUTPUT);

  // Pico-spezifisch: SPI-Pins explizit zuweisen
  SPI.setRX(16);    // MISO
  SPI.setTX(19);    // MOSI
  SPI.setSCK(18);   // SCK
  SPI.begin();

  // Hardware-Reset
  digitalWrite(RST_PIN, LOW);  delay(10);
  digitalWrite(RST_PIN, HIGH); delay(10);

  // Chip-Erkennung
  uint8_t ver = readReg(0x42);
  if (ver != 0x12) {
    Serial.print("SX1276 nicht gefunden! Version=0x");
    Serial.println(ver, HEX);
    while (1) tight_loop_contents();
  }

  writeReg(REG_OP_MODE, MODE_SLEEP); delay(10);

  // 869,500,000 / (32,000,000 / 2^19) = 0xD96000
  writeReg(REG_FRF_MSB, 0xD9);
  writeReg(REG_FRF_MID, 0x60);
  writeReg(REG_FRF_LSB, 0x00);

  // PA_BOOST +17 dBm
  writeReg(REG_PA_CONFIG, 0x8F);
  writeReg(REG_PA_DAC,    0x84);

  // BW=500kHz(1001) | CR=4/5(001) | ExplicitHeader(0) = 0x92
  writeReg(REG_MODEM_CFG1, 0x92);
  // ── Pflicht-Errata für BW=500kHz (SX1276 Datenblatt) ──
  writeReg(0x36, 0x02);
  writeReg(0x3A, 0x64);

  // BW=250kHz(1000) | CR=4/5(001) | ExplicitHeader(0) = 0x82
  //writeReg(REG_MODEM_CFG1, 0x82);  // war 0x92 (500kHz)

  // SF7(0111) | CRC=on = 0x74
  writeReg(REG_MODEM_CFG2, 0x74);
  // AGC auto
  writeReg(REG_MODEM_CFG3, 0x04);

  writeReg(REG_SYNC_WORD,    0x12);
  writeReg(REG_FIFO_TX_BASE, 0x00);
  writeReg(REG_FIFO_RX_BASE, 0x00);

  writeReg(REG_OP_MODE, MODE_STDBY);
  Serial.println("SX1276 OK – BW=500kHz SF7");
}

void lora_start_rx() {
  writeReg(REG_FIFO_ADDR_PTR, 0x00);
  writeReg(REG_IRQ_FLAGS,     0xFF);
  writeReg(REG_OP_MODE,       MODE_RX_CONT);
}

// ── Fragmentierung ───────────────────────────────────────
#define TX_BUF_SIZE    1024
#define LORA_MAX_PAY   255
#define FRAG_DATA_SIZE (LORA_MAX_PAY - 3)   // 252 Nutzbytes

uint8_t        shared_buf[TX_BUF_SIZE];
uint16_t       tx_len         = 0;
unsigned long  last_byte_time = 0;
const uint16_t SEND_TIMEOUT   = 10;
uint8_t        seq_nr         = 0;

// TX: Header + Daten direkt in FIFO – kein Zwischenpuffer
void sendFragmented(const uint8_t* data, uint16_t len) {
  uint8_t total_frags = (len + FRAG_DATA_SIZE - 1) / FRAG_DATA_SIZE;

  for (uint8_t i = 0; i < total_frags; i++) {
    uint16_t offset    = (uint16_t)i * FRAG_DATA_SIZE;
    uint8_t  chunk_len = (uint8_t)min((uint16_t)FRAG_DATA_SIZE, len - offset);

    writeReg(REG_OP_MODE,       MODE_STDBY);
    writeReg(REG_FIFO_ADDR_PTR, 0x00);
    writeReg(REG_PAYLOAD_LEN,   3 + chunk_len);

    SPI.beginTransaction(spi_cfg);
    digitalWrite(CS_PIN, LOW);
    SPI.transfer(REG_FIFO | 0x80);
    SPI.transfer(seq_nr);
    SPI.transfer(i);
    SPI.transfer(total_frags);
    for (uint8_t j = 0; j < chunk_len; j++) SPI.transfer(data[offset + j]);
    digitalWrite(CS_PIN, HIGH);
    SPI.endTransaction();

    writeReg(REG_OP_MODE, MODE_TX);

    unsigned long t = millis();
    while (!(readReg(REG_IRQ_FLAGS) & 0x08)) {
      if (millis() - t > 2000) {
        Serial.println("TX Timeout!");
        break;
      }
    }
    writeReg(REG_IRQ_FLAGS, 0xFF);
    writeReg(REG_OP_MODE,   MODE_STDBY);
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));  // ← TX blinken
  }
  seq_nr++;
}

// RX: erst 3 Byte Header, dann direkt in shared_buf
void lora_recv_to_shared() {
  uint8_t flags = readReg(REG_IRQ_FLAGS);
  if (!(flags & 0x40)) return;
  writeReg(REG_IRQ_FLAGS, 0xFF);
  if (flags & 0x20)      return;        // CRC-Fehler

  uint8_t total_len = readReg(REG_RX_NB_BYTES);
  if (total_len < 3) return;

  writeReg(REG_FIFO_ADDR_PTR, readReg(REG_FIFO_RX_CURR));

  // Transaktion 1: 3-Byte-Header lesen
  uint8_t hdr[3];
  SPI.beginTransaction(spi_cfg);
  digitalWrite(CS_PIN, LOW);
  SPI.transfer(REG_FIFO & 0x7F);
  hdr[0] = SPI.transfer(0);  // seq_nr
  hdr[1] = SPI.transfer(0);  // frag_idx
  hdr[2] = SPI.transfer(0);  // frag_total
  digitalWrite(CS_PIN, HIGH);
  SPI.endTransaction();

  uint8_t  payload_len = total_len - 3;
  uint16_t write_pos   = (uint16_t)hdr[1] * FRAG_DATA_SIZE;
  if (write_pos + payload_len > TX_BUF_SIZE) return;

  // Transaktion 2: Nutzdaten direkt an richtige Stelle in shared_buf
  SPI.beginTransaction(spi_cfg);
  digitalWrite(CS_PIN, LOW);
  SPI.transfer(REG_FIFO & 0x7F);
  for (uint8_t i = 0; i < payload_len; i++)
    shared_buf[write_pos + i] = SPI.transfer(0);
  digitalWrite(CS_PIN, HIGH);
  SPI.endTransaction();

  // Reassemblierung
  static uint8_t  rx_seq_last   = 0xFF;
  static uint8_t  rx_frags_got  = 0;
  static uint8_t  rx_frag_total = 0;
  static uint16_t rx_collected  = 0;

  if (hdr[0] != rx_seq_last) {
    rx_collected  = 0;
    rx_frags_got  = 0;
    rx_frag_total = hdr[2];
    rx_seq_last   = hdr[0];
  }
  rx_frags_got++;
  rx_collected += payload_len;

  if (rx_frags_got == rx_frag_total) {
    digitalWrite(LED_BUILTIN, HIGH); delay(20);            // ← RX blinken
    digitalWrite(LED_BUILTIN, LOW);
    Serial2.write(shared_buf, rx_collected);  // → RTCM-Gerät
    rx_collected = 0;
    rx_frags_got = 0;
  }
}

// ── Setup & Loop ─────────────────────────────────────────
void setup() {
  pinMode(LED_BUILTIN, OUTPUT);                         
  digitalWrite(LED_BUILTIN, LOW);
  Serial.begin(115200);       // USB – nur Debug
  Serial2.setTX(TX2);  
  Serial2.setRX(RX2);
  Serial2.begin(115200);      // UART1 GP8/GP9 – RTCM
  Serial2.setTimeout(2);

  // Kurz warten bis USB-Serial bereit (Pico-spezifisch)
  delay(1500);
  Serial.println("Starte...");

  lora_init();
  lora_start_rx();
}

void loop() {
  // BASE: Serial2 → shared_buf → LoRa
  while (Serial2.available() && tx_len < TX_BUF_SIZE) {
    shared_buf[tx_len++] = Serial2.read();
    last_byte_time = millis();
  }
  if (tx_len > 0 &&
      (tx_len >= TX_BUF_SIZE || millis() - last_byte_time > SEND_TIMEOUT)) {
    sendFragmented(shared_buf, tx_len);
    tx_len = 0;
    lora_start_rx();
  }

  // ROVER: LoRa → shared_buf → Serial2
  lora_recv_to_shared();
}
