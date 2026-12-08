//***************************************************************************************
//  all_seeing_eye -- "Uncanny Eyes" on MSP430FR6989 + BoosterPack MKII TFT
//  (Crystalfontz CFAF128128B-0145T, ST7735S), bare-register SPI driver, no TI grlib.
//
//  Eye renderer and animation logic adapted from Phil Burgess's Uncanny Eyes
//  (Adafruit, MIT license) via Bodmer's TFT_eSPI Animated_Eyes example.
//
//  Clocks: MCLK = SMCLK = 16 MHz DCO, SPI = 8 MHz, Timer_A0 = 1 ms tick
//
//  ---- ONE-TIME LINKER SETUP (required) ----------------------------------------------
//  eye_data.h puts the two big tables (sclera + iris, ~67 KB) in section ".eyedata_hi".
//  They don't fit in lower FRAM, so tell the linker to put them in upper FRAM:
//  open lnk_msp430fr6989.cmd, find the SECTIONS { ... } block, and add this line
//  inside it (next to the other .const / .text lines):
//
//      .eyedata_hi : {} > FRAM2
//
//  (If your MEMORY block names the region above 0x10000 something other than FRAM2,
//   use that name.)
//***************************************************************************************

#include <msp430.h>
#include <stdint.h>
#include "eye_data.h"

// Pupil size range (overrides the values in eye_data.h)
#undef  IRIS_MIN
#undef  IRIS_MAX
#define IRIS_MIN   78      // bright light: small pupil
#define IRIS_MAX   190     // darkness: large pupil

// ======================================================================================
//  Eye behavior options
// ======================================================================================
#define TRACKING            // upper eyelid follows the pupil
#define AUTOBLINK           // blink at random intervals
//#define LID_MIRROR        // uncomment if the eyelid shape looks backwards

// ======================================================================================
//  LCD control pins (plain GPIO)
// ======================================================================================

// Chip select: J2.13 -> P2.5
#define LCD_CS_SEL0   P2SEL0
#define LCD_CS_SEL1   P2SEL1
#define LCD_CS_DIR    P2DIR
#define LCD_CS_OUT    P2OUT
#define LCD_CS_BIT    BIT5

// Data/Command (register select): J4.31 -> P2.3
#define LCD_DC_SEL0   P2SEL0
#define LCD_DC_SEL1   P2SEL1
#define LCD_DC_DIR    P2DIR
#define LCD_DC_OUT    P2OUT
#define LCD_DC_BIT    BIT3

// Reset: J2.17 -> P9.4
#define LCD_RST_SEL0  P9SEL0
#define LCD_RST_SEL1  P9SEL1
#define LCD_RST_DIR   P9DIR
#define LCD_RST_OUT   P9OUT
#define LCD_RST_BIT   BIT4

// Backlight: J4.39 -> P2.6
#define LCD_BL_SEL0   P2SEL0
#define LCD_BL_SEL1   P2SEL1
#define LCD_BL_DIR    P2DIR
#define LCD_BL_OUT    P2OUT
#define LCD_BL_BIT    BIT6

#define LCD_CS_LOW()    (LCD_CS_OUT  &= ~LCD_CS_BIT)
#define LCD_CS_HIGH()   (LCD_CS_OUT  |=  LCD_CS_BIT)
#define LCD_DC_LOW()    (LCD_DC_OUT  &= ~LCD_DC_BIT)    // command
#define LCD_DC_HIGH()   (LCD_DC_OUT  |=  LCD_DC_BIT)    // data
#define LCD_RST_LOW()   (LCD_RST_OUT &= ~LCD_RST_BIT)
#define LCD_RST_HIGH()  (LCD_RST_OUT |=  LCD_RST_BIT)

// ======================================================================================
//  Display geometry
// ======================================================================================
#define LCD_WIDTH     128
#define LCD_HEIGHT    128
#define LCD_X_OFFSET  2
#define LCD_Y_OFFSET  1

#define COLOR_BLACK   0x0000

// ST7735S commands
#define ST_SWRESET    0x01
#define ST_SLPOUT     0x11
#define ST_DISPON     0x29
#define ST_CASET      0x2A
#define ST_RASET      0x2B
#define ST_RAMWR      0x2C
#define ST_MADCTL     0x36
#define ST_COLMOD     0x3A

// Delays assume MCLK = 16 MHz
#define MCLK_HZ       16000000UL
#define DELAY_MS(ms)  __delay_cycles((uint32_t)(ms) * (MCLK_HZ / 1000UL))

// ======================================================================================
//  I2C master on eUSCI_B1 (P4.0 = UCB1SDA, P4.1 = UCB1SCL) -> OPT3001 light sensor
// ======================================================================================
#define OPT3001_ADDR     0x44      // 7-bit address (ADDR pin to GND) -- verify in SLAU599
#define OPT3001_RESULT   0x00
#define OPT3001_CONFIG   0x01
#define OPT3001_MFG_ID   0x7E      // should read 0x5449 ("TI")
#define OPT3001_DEV_ID   0x7F      // should read 0x3001
#define OPT3001_CFG_VAL  0xC610    // auto range, 100 ms conversions, continuous

#define I2C_TIMEOUT      20000u    // loop count before giving up (a few ms)

// ---- Debug values: pause the debugger and look at these in the Watch panel --------------
volatile int      als_ret      = 99;   // last I2C result: 0 ok, -1 NACK, -2 timeout
volatile uint16_t als_mfg_id   = 0;    // expect 0x5449
volatile uint16_t als_dev_id   = 0;    // expect 0x3001
volatile uint16_t als_config   = 0;    // read back after writing (expect ~0xC610/0xC690)
volatile uint16_t als_raw      = 0;    // last good result register value
volatile uint32_t als_lux100   = 0;    // last good reading in hundredths of a lux
volatile uint16_t als_ok_count = 0;    // successful reads
volatile uint16_t als_err_count= 0;    // failed reads

void I2C_Setup(void) {
    UCB1CTLW0 = UCSWRST;                           // hold in reset
    UCB1CTLW0 = UCSWRST | UCMODE_3 | UCMST | UCSYNC | UCSSEL__SMCLK;
    UCB1BRW   = 160;                               // 16 MHz / 160 = 100 kHz

    // P4.0 = UCB1SDA, P4.1 = UCB1SCL.
    // If als_ret comes back -2 (timeout), check the FR6989 datasheet pin table for
    // P4.0/P4.1 and swap these two lines if UCB1 needs SEL1=0, SEL0=1.
    P4SEL1 |=  (BIT0 | BIT1);
    P4SEL0 &= ~(BIT0 | BIT1);

    UCB1CTLW0 &= ~UCSWRST;                         // release
}

// Send STOP, clear all flags -- used whenever something goes wrong
static void i2c_abort(void) {
    uint16_t t = I2C_TIMEOUT;
    UCB1CTLW0 |= UCTXSTP;
    while ((UCB1CTLW0 & UCTXSTP) && --t);
    UCB1IFG = 0;
}

// Wait for a condition; bail out on NACK or timeout (never hangs the eye)
#define I2C_WAIT(cond)                                              \
    do { uint16_t _t = I2C_TIMEOUT;                                 \
         while (!(cond)) {                                          \
             if (UCB1IFG & UCNACKIFG) { i2c_abort(); return -1; }   \
             if (--_t == 0)          { i2c_abort(); return -2; }    \
         } } while (0)

int i2c_write_word(uint8_t addr, uint8_t reg, uint16_t data) {
    UCB1I2CSA = addr;
    UCB1IFG = 0;                             // clear stale flags
    UCB1CTLW0 |= UCTR | UCTXSTT;             // transmit, START + address

    I2C_WAIT(UCB1IFG & UCTXIFG0);
    UCB1TXBUF = reg;                         // register pointer
    I2C_WAIT(!(UCB1CTLW0 & UCTXSTT));        // address ACKed

    I2C_WAIT(UCB1IFG & UCTXIFG0);
    UCB1TXBUF = data >> 8;                   // MSB
    I2C_WAIT(UCB1IFG & UCTXIFG0);
    UCB1TXBUF = data & 0xFF;                 // LSB
    I2C_WAIT(UCB1IFG & UCTXIFG0);

    UCB1CTLW0 |= UCTXSTP;
    I2C_WAIT(!(UCB1CTLW0 & UCTXSTP));
    return 0;
}

int i2c_read_word(uint8_t addr, uint8_t reg, uint16_t *data) {
    uint8_t msb, lsb;

    UCB1I2CSA = addr;
    UCB1IFG = 0;                             // clear stale flags (old NACK, old RX byte)
    UCB1CTLW0 |= UCTR | UCTXSTT;             // write phase: START + address

    I2C_WAIT(UCB1IFG & UCTXIFG0);
    UCB1TXBUF = reg;                         // register pointer
    I2C_WAIT(!(UCB1CTLW0 & UCTXSTT));
    I2C_WAIT(UCB1IFG & UCTXIFG0);            // pointer byte on its way

    UCB1CTLW0 &= ~UCTR;                      // read phase
    UCB1CTLW0 |= UCTXSTT;                    // repeated START
    I2C_WAIT(!(UCB1CTLW0 & UCTXSTT));

    I2C_WAIT(UCB1IFG & UCRXIFG0);
    msb = UCB1RXBUF;
    UCB1CTLW0 |= UCTXSTP;                    // STOP after the next (last) byte
    I2C_WAIT(UCB1IFG & UCRXIFG0);
    lsb = UCB1RXBUF;
    I2C_WAIT(!(UCB1CTLW0 & UCTXSTP));

    *data = ((uint16_t)msb << 8) | lsb;
    return 0;
}

// ---- OPT3001 -----------------------------------------------------------------------------
// Startup: check IDs, write config, read it back. Returns 0 if the sensor looks right.
int OPT3001_Init(void) {
    uint16_t v;

    als_ret = i2c_read_word(OPT3001_ADDR, OPT3001_MFG_ID, &v);
    if (als_ret) return als_ret;
    als_mfg_id = v;

    als_ret = i2c_read_word(OPT3001_ADDR, OPT3001_DEV_ID, &v);
    if (als_ret) return als_ret;
    als_dev_id = v;

    als_ret = i2c_write_word(OPT3001_ADDR, OPT3001_CONFIG, OPT3001_CFG_VAL);
    if (als_ret) return als_ret;

    als_ret = i2c_read_word(OPT3001_ADDR, OPT3001_CONFIG, &v);
    if (als_ret) return als_ret;
    als_config = v;

    return (als_mfg_id == 0x5449 && als_dev_id == 0x3001) ? 0 : -3;
}

// Read the light level. Returns 0 and updates als_raw / als_lux100 on success.
int OPT3001_Read(void) {
    uint16_t v;
    uint8_t  E;

    als_ret = i2c_read_word(OPT3001_ADDR, OPT3001_RESULT, &v);
    if (als_ret) { als_err_count++; return als_ret; }

    E = v >> 12;
    if (E > 11) { als_err_count++; return -4; }   // impossible exponent -> bad read

    als_raw    = v;
    als_lux100 = (uint32_t)(v & 0x0FFF) << E;      // lux x 100 = R << E
    als_ok_count++;
    return 0;
}

// log2(v) in 1/16 steps (e.g. v = 1024 -> 160). Cheap integer approximation.
static uint16_t log2x16(uint32_t v) {
    int8_t b = 31;
    if (v == 0) return 0;
    while (!(v & (1UL << b))) b--;
    if (b >= 4) return (uint16_t)b * 16 + ((v >> (b - 4)) & 0x0F);
    return (uint16_t)b * 16 + ((v << (4 - b)) & 0x0F);
}

// Light -> pupil size. Log scale so it reacts across dim AND bright conditions.
//   ~1 lux (dark room)     -> IRIS_MAX (big pupil)
//   ~2000 lux (bright lamp) -> IRIS_MIN (small pupil)
#define ALS_DARK_LOG16    106     // log2(100)    * 16  ->   1.00 lux
#define ALS_BRIGHT_LOG16  282     // log2(200000) * 16  -> 2000.00 lux

static uint16_t Lux_To_Iris(uint32_t lux100) {
    uint16_t l = log2x16(lux100);
    if (l <= ALS_DARK_LOG16)   return IRIS_MAX;
    if (l >= ALS_BRIGHT_LOG16) return IRIS_MIN;
    return IRIS_MAX - (uint16_t)(((uint32_t)(l - ALS_DARK_LOG16) * (IRIS_MAX - IRIS_MIN))
                                 / (ALS_BRIGHT_LOG16 - ALS_DARK_LOG16));
}

// ======================================================================================
//  Clock: DCO -> 16 MHz (MCLK, SMCLK)
// ======================================================================================
void Clock_Init_16MHz(void) {
    FRCTL0 = FRCTLPW | NWAITS_1;            // FRAM needs 1 wait state above 8 MHz

    CSCTL0_H = CSKEY_H;                      // unlock clock registers
    CSCTL1 = DCORSEL | DCOFSEL_4;            // DCO = 16 MHz
    CSCTL2 = SELA__VLOCLK | SELS__DCOCLK | SELM__DCOCLK;
    CSCTL3 = DIVA__4 | DIVS__4 | DIVM__4;    // erratum CS12: divide by 4 while DCO settles
    __delay_cycles(60);
    CSCTL3 = DIVA__1 | DIVS__1 | DIVM__1;    // then full speed
    CSCTL0_H = 0;                            // lock clock registers
}

// ======================================================================================
//  1 ms system tick (Timer_A0) + tiny random number generator
// ======================================================================================
static volatile uint32_t g_ms = 0;

void Timer_Init(void) {
    TA0CCR0  = 2000 - 1;                     // 16 MHz / 8 = 2 MHz -> 2000 counts = 1 ms
    TA0CCTL0 = CCIE;
    TA0CTL   = TASSEL__SMCLK | ID__8 | MC__UP | TACLR;
}

#pragma vector = TIMER0_A0_VECTOR
__interrupt void Timer0_A0_ISR(void) {
    g_ms++;
}

// 32-bit read on a 16-bit CPU isn't atomic: read until two reads agree
static uint32_t millis(void) {
    uint32_t a, b;
    do { a = g_ms; b = g_ms; } while (a != b);
    return a;
}

static uint32_t rng_state = 0x1234ABCDUL;

static uint32_t rand32(void) {               // xorshift32
    uint32_t x = rng_state;
    x ^= x << 13; x ^= x >> 17; x ^= x << 5;
    return rng_state = x;
}

static int32_t random_range(int32_t lo, int32_t hi) {   // lo <= r < hi
    if (hi <= lo) return lo;
    return lo + (int32_t)(rand32() % (uint32_t)(hi - lo));
}

// ======================================================================================
//  SPI (eUSCI_B0)
// ======================================================================================
void Create_Spi(void) {
    UCB0CTLW0 |= UCSWRST;

    UCB0CTLW0 = UCSWRST          // stay in reset until configured
              | UCSSEL__SMCLK    // clock source = SMCLK (16 MHz)
              | UCSYNC           // synchronous mode (SPI)
              | UCMST            // master
              | UCMSB            // MSB first
              | UCCKPH           // capture on 1st (rising) edge
              | UCMODE_0;        // 3-pin SPI; CS/DC are GPIO

    UCB0BRW = 2;                 // SPI = 16 MHz / 2 = 8 MHz (ST7735S max ~15 MHz)

    P1SEL1 &= ~(BIT4 | BIT6);    // P1.4 -> UCB0CLK, P1.6 -> UCB0SIMO
    P1SEL0 |=  (BIT4 | BIT6);

    UCB0CTLW0 &= ~UCSWRST;
}

static void SPI_Send(uint8_t b) {
    while (!(UCB0IFG & UCTXIFG));
    UCB0TXBUF = b;
}

static void SPI_Wait(void) {
    while (UCB0STATW & UCBUSY);
}

// ======================================================================================
//  LCD GPIO
// ======================================================================================
void LCD_GPIO_Init(void) {
    LCD_CS_SEL1 &= ~LCD_CS_BIT;  LCD_CS_SEL0 &= ~LCD_CS_BIT;
    LCD_CS_OUT  |=  LCD_CS_BIT;  LCD_CS_DIR  |=  LCD_CS_BIT;

    LCD_DC_SEL1 &= ~LCD_DC_BIT;  LCD_DC_SEL0 &= ~LCD_DC_BIT;
    LCD_DC_OUT  |=  LCD_DC_BIT;  LCD_DC_DIR  |=  LCD_DC_BIT;

    LCD_RST_SEL1 &= ~LCD_RST_BIT; LCD_RST_SEL0 &= ~LCD_RST_BIT;
    LCD_RST_OUT  |=  LCD_RST_BIT; LCD_RST_DIR  |=  LCD_RST_BIT;

    LCD_BL_SEL1 &= ~LCD_BL_BIT;  LCD_BL_SEL0 &= ~LCD_BL_BIT;
    LCD_BL_OUT  |=  LCD_BL_BIT;  LCD_BL_DIR  |=  LCD_BL_BIT;
}

// ======================================================================================
//  Low-level LCD transfers
// ======================================================================================
static void LCD_Command(uint8_t cmd) {
    LCD_DC_LOW();
    LCD_CS_LOW();
    SPI_Send(cmd);
    SPI_Wait();
    LCD_CS_HIGH();
}

static void LCD_Data(uint8_t d) {
    LCD_DC_HIGH();
    LCD_CS_LOW();
    SPI_Send(d);
    SPI_Wait();
    LCD_CS_HIGH();
}

void LCD_Init(void) {
    LCD_RST_LOW();
    DELAY_MS(1);
    LCD_RST_HIGH();
    DELAY_MS(120);

    LCD_Command(ST_SWRESET);
    DELAY_MS(150);

    LCD_Command(ST_SLPOUT);
    DELAY_MS(120);

    LCD_Command(ST_COLMOD);
    LCD_Data(0x05);              // 16 bits/pixel (RGB565)

    LCD_Command(ST_MADCTL);
    LCD_Data(0x00);              // adjust if image is flipped or red/blue swapped

    LCD_Command(ST_DISPON);
    DELAY_MS(10);
}

static void LCD_SetWindow(uint8_t x0, uint8_t y0, uint8_t x1, uint8_t y1) {
    uint16_t xs = x0 + LCD_X_OFFSET, xe = x1 + LCD_X_OFFSET;
    uint16_t ys = y0 + LCD_Y_OFFSET, ye = y1 + LCD_Y_OFFSET;

    LCD_Command(ST_CASET);
    LCD_Data(xs >> 8); LCD_Data(xs & 0xFF);
    LCD_Data(xe >> 8); LCD_Data(xe & 0xFF);

    LCD_Command(ST_RASET);
    LCD_Data(ys >> 8); LCD_Data(ys & 0xFF);
    LCD_Data(ye >> 8); LCD_Data(ye & 0xFF);

    LCD_Command(ST_RAMWR);
}

void LCD_FillRect(uint8_t x, uint8_t y, uint8_t w, uint8_t h, uint16_t color) {
    uint32_t n;
    uint8_t hi = color >> 8, lo = color & 0xFF;

    if (w == 0 || h == 0) return;
    if (x >= LCD_WIDTH || y >= LCD_HEIGHT) return;
    if (x + w > LCD_WIDTH)  w = LCD_WIDTH  - x;
    if (y + h > LCD_HEIGHT) h = LCD_HEIGHT - y;

    LCD_SetWindow(x, y, x + w - 1, y + h - 1);

    LCD_DC_HIGH();
    LCD_CS_LOW();
    for (n = (uint32_t)w * h; n > 0; n--) {
        SPI_Send(hi);
        SPI_Send(lo);
    }
    SPI_Wait();
    LCD_CS_HIGH();
}

void LCD_FillScreen(uint16_t color) {
    LCD_FillRect(0, 0, LCD_WIDTH, LCD_HEIGHT, color);
}

// ======================================================================================
//  STATUS TEXT  ("MANUAL MODE: ON" / "MANUAL MODE: OFF" across the top of the screen)
//  Drawn inside drawEye() as part of the same pixel stream, so it never flickers.
// ======================================================================================
#define TEXT_BAND_H   10            // top rows reserved for the text (black background)
#define TEXT_Y        1             // first glyph row inside the band
#define CHAR_W        6             // 5-pixel glyph + 1 pixel gap
#define COLOR_WHITE   0xFFFF
#define COLOR_GREEN   0x07E0
#define COLOR_RED     0xF800

// 5x7 glyphs, one byte per column, bit 0 = top row (classic 5x7 LCD font).
// Only the characters this label needs.
static const uint8_t font5x7[][5] = {
    {0x00,0x00,0x00,0x00,0x00},   // 0  ' '
    {0x00,0x36,0x36,0x00,0x00},   // 1  ':'
    {0x7C,0x12,0x11,0x12,0x7C},   // 2  'A'
    {0x7F,0x41,0x41,0x22,0x1C},   // 3  'D'
    {0x7F,0x49,0x49,0x49,0x41},   // 4  'E'
    {0x7F,0x09,0x09,0x09,0x01},   // 5  'F'
    {0x7F,0x40,0x40,0x40,0x40},   // 6  'L'
    {0x7F,0x02,0x0C,0x02,0x7F},   // 7  'M'
    {0x7F,0x04,0x08,0x10,0x7F},   // 8  'N'
    {0x3E,0x41,0x41,0x41,0x3E},   // 9  'O'
    {0x3F,0x40,0x40,0x40,0x3F},   // 10 'U'
};

static const uint8_t *glyph(char c) {
    switch (c) {
        case ':': return font5x7[1];
        case 'A': return font5x7[2];
        case 'D': return font5x7[3];
        case 'E': return font5x7[4];
        case 'F': return font5x7[5];
        case 'L': return font5x7[6];
        case 'M': return font5x7[7];
        case 'N': return font5x7[8];
        case 'O': return font5x7[9];
        case 'U': return font5x7[10];
        default:  return font5x7[0];
    }
}

// Send one row of the text band (row 0..TEXT_BAND_H-1) straight to the SPI stream
static void drawTextRow(uint8_t row, uint8_t manualOn) {
    static const char label[] = "MANUAL MODE: ";       // 13 chars, white
    const char *state  = manualOn ? "ON" : "OFF";
    uint16_t stateColor = manualOn ? COLOR_GREEN : COLOR_RED;
    uint8_t  len   = 13 + (manualOn ? 2 : 3);
    uint8_t  textX = (LCD_WIDTH - len * CHAR_W) / 2;    // centered
    int8_t   gy    = (int8_t)row - TEXT_Y;              // glyph row 0..6
    uint8_t  x;

    for (x = 0; x < LCD_WIDTH; x++) {
        uint16_t p = COLOR_BLACK;
        if (gy >= 0 && gy < 7 && x >= textX && x < textX + len * CHAR_W) {
            uint8_t ci = (x - textX) / CHAR_W;          // which character
            uint8_t cx = (x - textX) % CHAR_W;          // column inside it
            if (cx < 5) {
                char c = (ci < 13) ? label[ci] : state[ci - 13];
                if ((glyph(c)[cx] >> gy) & 1)
                    p = (ci < 13) ? COLOR_WHITE : stateColor;
            }
        }
        while (!(UCB0IFG & UCTXIFG));
        UCB0TXBUF = p >> 8;
        while (!(UCB0IFG & UCTXIFG));
        UCB0TXBUF = p & 0xFF;
    }
}

// ======================================================================================
//  EYE RENDERER
//  Draws one full 128x128 frame. For every pixel it picks, in priority order:
//    eyelid (black) -> sclera image -> iris (looked up through the polar map, which
//    lets the pupil grow/shrink without storing extra images)
// ======================================================================================
static void drawEye(uint16_t iScale,     // iris scale (IRIS_MIN..IRIS_MAX)
                    uint16_t scleraX,    // top-left of the 128x128 window into sclera
                    uint16_t scleraY,
                    uint8_t  uT,         // upper eyelid threshold
                    uint8_t  lT,         // lower eyelid threshold
                    uint8_t  manualOn) { // status text: 1 = "ON" (green), 0 = "OFF" (red)
    uint8_t  screenX, screenY;
    int16_t  irisX, irisY, irisX0;
    uint16_t p, d, a;
    const uint8_t  *upRow, *loRow;
    const uint16_t *scRow;

    LCD_SetWindow(0, 0, LCD_WIDTH - 1, LCD_HEIGHT - 1);
    LCD_DC_HIGH();
    LCD_CS_LOW();

    irisY  = (int16_t)scleraY - (SCLERA_HEIGHT - IRIS_HEIGHT) / 2;
    irisX0 = (int16_t)scleraX - (SCLERA_WIDTH  - IRIS_WIDTH)  / 2;

    for (screenY = 0; screenY < LCD_HEIGHT; screenY++, irisY++) {
        if (screenY < TEXT_BAND_H) {                  // status text band at the top
            drawTextRow(screenY, manualOn);
            continue;
        }
        upRow = &upper[(uint16_t)(screenY >> 1) * LID_WIDTH];     // lids stored at half res
        loRow = &lower[(uint16_t)(screenY >> 1) * LID_WIDTH];
        scRow = &sclera[(uint16_t)(scleraY + screenY) * SCLERA_WIDTH + scleraX];
        irisX = irisX0;

        for (screenX = 0; screenX < LCD_WIDTH; screenX++, irisX++) {
#ifdef LID_MIRROR
            uint8_t lidX = (LID_WIDTH - 1) - (screenX >> 1);
#else
            uint8_t lidX = screenX >> 1;
#endif
            if ((loRow[lidX] <= lT) || (upRow[lidX] <= uT)) {
                p = 0;                                            // covered by eyelid
            } else if ((irisY < 0) || (irisY >= IRIS_HEIGHT) ||
                       (irisX < 0) || (irisX >= IRIS_WIDTH)) {
                p = scRow[screenX];                               // sclera
            } else {
                p = polar[(uint16_t)irisY * IRIS_WIDTH + irisX];  // angle/distance
                d = (iScale * (p & 0x7F)) >> 7;                   // distance -> iris row
                if (d < IRIS_MAP_HEIGHT) {
                    a = p >> 9;                                   // angle -> iris column (0..127)
                    p = iris[d * IRIS_MAP_WIDTH + a];
                } else {
                    p = scRow[screenX];                           // outside iris
                }
            }
            while (!(UCB0IFG & UCTXIFG));
            UCB0TXBUF = p >> 8;                                   // RGB565, high byte first
            while (!(UCB0IFG & UCTXIFG));
            UCB0TXBUF = p & 0xFF;
        }
    }
    SPI_Wait();
    LCD_CS_HIGH();
}

// ======================================================================================
//  JOYSTICK + MODE BUTTON (BoosterPack MKII)
//    Joystick X : J1.2  -> P9.2 = ADC12 channel A10
//    Joystick Y : J3.26 -> P8.7 = ADC12 channel A4
//    Select     : J1.5  -> P3.2 (press the stick down) -> toggles AUTO / JOYSTICK mode
//  Verify these against SLAU599 Table 2-x (joystick) and the LaunchPad pinout.
// ======================================================================================
#define MODE_AUTO       0       // eye wanders on its own
#define MODE_JOYSTICK   1       // eye is steered by the joystick and stays where you leave it

#define JOY_INVERT_X          // uncomment if pushing right makes the eye look left
#define JOY_INVERT_Y          // uncomment if pushing up makes the eye look down
#define JOY_DEADZONE    200     // ADC counts around center that count as "not pushed"
#define JOY_SPEED_DIV   2048    // bigger = slower (full push crosses the eye in ~1 s)

volatile uint8_t  eyeMode        = MODE_AUTO;
static volatile uint8_t  modeToggleRequest = 0;
static volatile uint32_t lastPressTime     = 0;

static uint16_t joyCenterX = 2048, joyCenterY = 2048;   // calibrated at startup
volatile uint16_t joy_rawX, joy_rawY;                   // debug: last ADC readings

void Joystick_Init(void) {
    // Analog pins: SEL1 = SEL0 = 1 selects the ADC input function
    P9SEL1 |= BIT2;  P9SEL0 |= BIT2;        // P9.2 = A10 (X)
    P8SEL1 |= BIT7;  P8SEL0 |= BIT7;        // P8.7 = A4  (Y)

    // ADC12_B: 12-bit, AVCC reference, sample X then Y as a 2-channel sequence
    ADC12CTL0 &= ~ADC12ENC;
    ADC12CTL0  = ADC12SHT0_2 | ADC12ON | ADC12MSC;   // 16-cycle sample, multi-sample
    ADC12CTL1  = ADC12SHP | ADC12CONSEQ_1;            // sample timer, sequence of channels
    ADC12CTL2  = ADC12RES_2;                          // 12-bit (0..4095)
    ADC12MCTL0 = ADC12INCH_10;                        // MEM0 <- A10 (X)
    ADC12MCTL1 = ADC12INCH_4 | ADC12EOS;              // MEM1 <- A4  (Y), end of sequence
    ADC12CTL0 |= ADC12ENC;

    // Select button: input with pull-up, interrupt on press (falling edge)
    P3DIR &= ~BIT2;
    P3REN |=  BIT2;
    P3OUT |=  BIT2;
    P3IES |=  BIT2;
    P3IFG &= ~BIT2;
    P3IE  |=  BIT2;
}

static void Joystick_Read(uint16_t *x, uint16_t *y) {
    ADC12CTL0 |= ADC12SC;                             // start the X,Y sequence
    while (!(ADC12IFGR0 & ADC12IFG1));                // wait for the last (Y) result
    *x = ADC12MEM0;                                   // reading MEMx clears its flag
    *y = ADC12MEM1;
    joy_rawX = *x;
    joy_rawY = *y;
}

// Call once at startup with the stick untouched
void Joystick_Calibrate(void) {
    uint32_t sx = 0, sy = 0;
    uint16_t x, y;
    uint8_t i;
    for (i = 0; i < 16; i++) { Joystick_Read(&x, &y); sx += x; sy += y; }
    joyCenterX = sx / 16;
    joyCenterY = sy / 16;
}

// Stick deflection from center, with deadzone, roughly -2048..+2047
static int16_t joy_axis(uint16_t raw, uint16_t center) {
    int16_t v = (int16_t)raw - (int16_t)center;
    if (v >  JOY_DEADZONE) return v - JOY_DEADZONE;
    if (v < -JOY_DEADZONE) return v + JOY_DEADZONE;
    return 0;
}

// Select button press -> ask the main loop to switch modes (200 ms debounce)
#pragma vector = PORT3_VECTOR
__interrupt void Port3_ISR(void) {
    if (P3IFG & BIT2) {
        if ((g_ms - lastPressTime) > 200) modeToggleRequest = 1;
        lastPressTime = g_ms;
        P3IFG &= ~BIT2;
    }
}

// ======================================================================================
//  EYE ANIMATION
// ======================================================================================
static const uint8_t ease[] = {     // ease in/out curve 3t^2 - 2t^3
    0,  0,  0,  0,  0,  0,  0,  1,  1,  1,  1,  1,  2,  2,  2,  3,
    3,  3,  4,  4,  4,  5,  5,  6,  6,  7,  7,  8,  9,  9, 10, 10,
   11, 12, 12, 13, 14, 15, 15, 16, 17, 18, 18, 19, 20, 21, 22, 23,
   24, 25, 26, 27, 27, 28, 29, 30, 31, 33, 34, 35, 36, 37, 38, 39,
   40, 41, 42, 44, 45, 46, 47, 48, 50, 51, 52, 53, 54, 56, 57, 58,
   60, 61, 62, 63, 65, 66, 67, 69, 70, 72, 73, 74, 76, 77, 78, 80,
   81, 83, 84, 85, 87, 88, 90, 91, 93, 94, 96, 97, 98,100,101,103,
  104,106,107,109,110,112,113,115,116,118,119,121,122,124,125,127,
  128,130,131,133,134,136,137,139,140,142,143,145,146,148,149,151,
  152,154,155,157,158,159,161,162,164,165,167,168,170,171,172,174,
  175,177,178,179,181,182,183,185,186,188,189,190,192,193,194,195,
  197,198,199,201,202,203,204,205,207,208,209,210,211,213,214,215,
  216,217,218,219,220,221,222,224,225,226,227,228,228,229,230,231,
  232,233,234,235,236,237,237,238,239,240,240,241,242,243,243,244,
  245,245,246,246,247,248,248,249,249,250,250,251,251,251,252,252,
  252,253,253,253,254,254,254,254,254,255,255,255,255,255,255,255
};

#define NOBLINK 0
#define ENBLINK 1     // closing
#define DEBLINK 2     // opening

static struct {
    uint8_t  state;
    uint32_t duration;    // ms
    uint32_t startTime;   // ms
} blink = { NOBLINK, 0, 0 };

// Draw one animation frame. All times are in milliseconds (original used microseconds).
static void frame(uint16_t iScale) {
    int16_t  eyeX, eyeY;
    uint32_t t = millis();

    // ---- Eye position ----------------------------------------------------------------
    //  Both modes produce eyeX / eyeY in 0..1023 "look" units (same as the original code).
    static uint8_t  eyeInMotion      = 0;
    static int16_t  eyeOldX = 512, eyeOldY = 512, eyeNewX = 512, eyeNewY = 512;
    static uint32_t eyeMoveStartTime = 0;
    static uint32_t eyeMoveDuration  = 0;
    static int16_t  curX = 512, curY = 512;         // where the eye is right now
    static uint32_t lastFrameTime    = 0;
    uint32_t frameDt = t - lastFrameTime;
    lastFrameTime = t;

    // Mode switch requested by the button? Continue from the current position (no jump).
    if (modeToggleRequest) {
        modeToggleRequest = 0;
        eyeMode = (eyeMode == MODE_AUTO) ? MODE_JOYSTICK : MODE_AUTO;
        eyeOldX = eyeNewX = curX;
        eyeOldY = eyeNewY = curY;
        eyeInMotion      = 0;
        eyeMoveStartTime = t;
        eyeMoveDuration  = 500;                     // auto mode: short pause before wandering
    }

    if (eyeMode == MODE_JOYSTICK) {
        // Rate control: stick deflection moves the eye; let go and it stays put.
        uint16_t rx, ry;
        int16_t  jx, jy;
        int32_t  nx, ny;
        if (frameDt > 250) frameDt = 250;          // don't leap after a long pause
        Joystick_Read(&rx, &ry);
        jx = joy_axis(rx, joyCenterX);
        jy = joy_axis(ry, joyCenterY);
#ifdef JOY_INVERT_X
        jx = -jx;
#endif
#ifdef JOY_INVERT_Y
        jy = -jy;
#endif
        // Screen geometry: a LARGER sclera offset shifts the iris LEFT / UP on screen,
        // so "push right" subtracts from X and "push up" adds to Y.
        nx = curX - ((int32_t)jx * (int32_t)frameDt) / JOY_SPEED_DIV;
        ny = curY + ((int32_t)jy * (int32_t)frameDt) / JOY_SPEED_DIV;
        if (nx < 0) nx = 0;
        if (nx > 1023) nx = 1023;
        if (ny < 0) ny = 0;
        if (ny > 1023) ny = 1023;
        eyeX = (int16_t)nx;
        eyeY = (int16_t)ny;
    } else {
        // Autonomous motion: move to a random point, hold, repeat
        uint32_t dt = t - eyeMoveStartTime;
        if (eyeInMotion) {
            if (dt >= eyeMoveDuration) {                 // destination reached
                eyeInMotion      = 0;
                eyeMoveDuration  = random_range(0, 3000);  // hold 0-3 s
                eyeMoveStartTime = t;
                eyeX = eyeOldX = eyeNewX;
                eyeY = eyeOldY = eyeNewY;
            } else {                                     // interpolate along ease curve
                int16_t e = ease[(255UL * dt) / eyeMoveDuration] + 1;
                eyeX = eyeOldX + (int16_t)(((int32_t)(eyeNewX - eyeOldX) * e) / 256);
                eyeY = eyeOldY + (int16_t)(((int32_t)(eyeNewY - eyeOldY) * e) / 256);
            }
        } else {
            eyeX = eyeOldX;
            eyeY = eyeOldY;
            if (dt > eyeMoveDuration) {                  // start a new move
                int32_t dx, dy;
                do {                                     // random point inside a circle
                    eyeNewX = random_range(0, 1024);
                    eyeNewY = random_range(0, 1024);
                    dx = (eyeNewX * 2L) - 1023;
                    dy = (eyeNewY * 2L) - 1023;
                } while ((dx * dx + dy * dy) > (1023L * 1023L));
                eyeMoveDuration  = random_range(72, 144); // ~1/14 - 1/7 s
                eyeMoveStartTime = t;
                eyeInMotion      = 1;
            }
        }
    }
    curX = eyeX;
    curY = eyeY;

    // ---- Blinking -------------------------------------------------------------------
#ifdef AUTOBLINK
    static uint32_t timeOfLastBlink = 0, timeToNextBlink = 0;
    if ((t - timeOfLastBlink) >= timeToNextBlink) {
        uint32_t blinkDuration = random_range(36, 72);
        timeOfLastBlink = t;
        if (blink.state == NOBLINK) {
            blink.state     = ENBLINK;
            blink.startTime = t;
            blink.duration  = blinkDuration;
        }
        timeToNextBlink = blinkDuration * 3 + random_range(0, 4000);
    }
#endif

    if (blink.state) {
        if ((t - blink.startTime) >= blink.duration) {
            if (++blink.state > DEBLINK) {
                blink.state = NOBLINK;
            } else {                                 // closing done -> opening (half speed)
                blink.duration *= 2;
                blink.startTime = t;
            }
        }
    }

    // ---- Convert 0-1023 position to sclera pixel offset ------------------------------
    eyeX = (int16_t)(((int32_t)eyeX * (SCLERA_WIDTH  - LCD_WIDTH))  / 1023);
    eyeY = (int16_t)(((int32_t)eyeY * (SCLERA_HEIGHT - LCD_HEIGHT)) / 1023);
    if (eyeX < 0) eyeX = 0;
    if (eyeY < 0) eyeY = 0;
    if (eyeX > (SCLERA_WIDTH  - LCD_WIDTH))  eyeX = SCLERA_WIDTH  - LCD_WIDTH;
    if (eyeY > (SCLERA_HEIGHT - LCD_HEIGHT)) eyeY = SCLERA_HEIGHT - LCD_HEIGHT;

    // ---- Eyelid thresholds ------------------------------------------------------------
    static uint8_t uThreshold = 128;
    uint8_t lThreshold, n;
#ifdef TRACKING
    {
        int16_t sampleX = SCLERA_WIDTH  / 2 - (eyeX / 2);
        int16_t sampleY = SCLERA_HEIGHT / 2 - (eyeY + IRIS_HEIGHT / 4);
        if (sampleY < 0) {
            n = 0;
        } else {
            uint16_t row = (uint16_t)(sampleY >> 1) * LID_WIDTH;
            n = (upper[row + (sampleX >> 1)] +
                 upper[row + ((LCD_WIDTH - 1 - sampleX) >> 1)]) / 2;
        }
        uThreshold = (uThreshold * 3 + n) / 4;   // smooth
        lThreshold = 254 - uThreshold;
    }
#else
    uThreshold = lThreshold = 0;
#endif

    if (blink.state) {                           // blend thresholds toward "closed"
        uint32_t s = t - blink.startTime;
        if (s >= blink.duration) s = 255;
        else                     s = 255 * s / blink.duration;
        s          = (blink.state == DEBLINK) ? 1 + s : 256 - s;
        n          = (uint8_t)((uThreshold * s + 254 * (257 - s)) / 256);
        lThreshold = (uint8_t)((lThreshold * s + 254 * (257 - s)) / 256);
    } else {
        n = uThreshold;
    }

    drawEye(iScale, (uint16_t)eyeX, (uint16_t)eyeY, n, lThreshold,
            eyeMode == MODE_JOYSTICK);
}

// ---- Pupil size: driven only by the OPT3001 light sensor -------------------------------
//  Every 150 ms: read the sensor and set the target size (bright -> IRIS_MIN, dark -> IRIS_MAX).
//  Every frame: ease 1/8 of the way toward the target.
//  If the sensor isn't responding, the pupil holds its size and the sensor is re-checked
//  once a second.
static uint8_t als_ready = 0;              // set in main if OPT3001_Init() succeeded

static uint16_t updateIris(void) {
    static uint16_t irisValue  = ((IRIS_MIN + IRIS_MAX) / 2) << 4;   // x16 fixed point
    static uint16_t irisTarget = (IRIS_MIN + IRIS_MAX) / 2;
    static uint32_t nextRead   = 0;
    uint32_t t = millis();

    if ((int32_t)(t - nextRead) >= 0) {
        if (als_ready) {
            if (OPT3001_Read() == 0) {                      // new good reading?
                irisTarget = Lux_To_Iris(als_lux100);
            }                                               // else keep the last target
            nextRead = t + 150;
        } else {
            als_ready = (OPT3001_Init() == 0);              // sensor missing: retry
            nextRead  = t + 1000;
        }
    }
    irisValue = (irisValue * 7 + (irisTarget << 4)) / 8;            // smooth approach
    return irisValue >> 4;
}

// ======================================================================================
//  main
// ======================================================================================
int main(void) {

    WDTCTL = WDTPW | WDTHOLD;        // stop watchdog

    Clock_Init_16MHz();

    P1DIR |= BIT0;                   // LED1 (heartbeat)
    P1OUT &= ~BIT0;

    LCD_GPIO_Init();                 // configure LCD pins while still locked

    PM5CTL0 &= ~LOCKLPM5;            // release GPIO from high-impedance lock

    I2C_Setup();
    Joystick_Init();
    Create_Spi();
    Timer_Init();
    __enable_interrupt();

    LCD_Init();
    LCD_FillScreen(COLOR_BLACK);

    Joystick_Calibrate();            // don't touch the stick during startup

    // ---- Light sensor check ---------------------------------------------------------
    // Put a breakpoint on the "als_ready = ..." line and check in the Watch panel:
    //   als_ret 0, als_mfg_id 0x5449, als_dev_id 0x3001  -> sensor OK
    //   als_ret -1 -> NACK (wrong address / sensor not connected)
    //   als_ret -2 -> timeout (pins/SEL bits/pull-ups)
    //   als_ret -3 -> answered, but IDs wrong (wrong device/address)
    DELAY_MS(5);
    als_ret = OPT3001_Init();
    als_ready = (als_ret == 0);

    // Press the joystick straight down to switch between AUTO and JOYSTICK mode.
    while (1) {
        frame(updateIris());
        P1OUT ^= BIT0;               // LED toggles once per frame
    }
}