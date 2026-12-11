// User_Setup.h — Josh's board: 3.5" Sunton ESP32-3248S035 class (single USB-C)
// Board ID confirmed 2026-10-07 via Amazon listing: ST7796S, 320x480.
// This explains the whole saga: ILI9341-family inits partially work on an
// ST7796S (command-compatible), but at the wrong resolution -> inverted /
// smeared / shifting colors. Correct driver + 320x480 below.
// Pins are the same LCD SPI bus as the 2.8" CYD (empirically confirmed:
// backlight glow on GPIO 27 during probe test).
#define USER_SETUP_LOADED
// TEST: ILI9488-class 18-bit panel hypothesis (explains 16->18 bit scramble:
// wrong colors that don't respond to inversion + unreadable bitmap text)
#define ILI9488_DRIVER
#define TFT_WIDTH  320
#define TFT_HEIGHT 480
#define TFT_MOSI 13
#define TFT_MISO 12            // 2026-10-07: was MISSING — bus was write-only, touch reads all returned 0
#define TOUCH_CS 33            // XPT2046 chip select (confirmed live penIRQ on 36)
#define TFT_SCLK 14
#define TFT_CS   15
#define TFT_DC    2
#define TFT_RST  -1
#define TFT_BL   27
#define TFT_BACKLIGHT_ON HIGH
#define TFT_INVERSION_OFF
// Josh 2026-10-07: fills render CORRECT colors at 40MHz but bitmap text
// vanishes = classic ILI9488-over-SPI overclock: long fill bursts survive,
// short per-glyph transactions get lost. Known fix: drop below ~30MHz.
#define SPI_FREQUENCY       27000000
#define SPI_READ_FREQUENCY  20000000
#define SPI_TOUCH_FREQUENCY  2500000

// 2026-10-07 ROOT CAUSE OF "NO TEXT EVER": no LOAD_ defines = zero fonts
// compiled into any firmware. Fills need no fonts (why squares always worked);
// text needs glyph data that was never present. Not an SPI clock problem.
#define LOAD_GLCD            // font 0/1 basic
#define LOAD_FONT2           // small 16px
#define LOAD_FONT4           // medium 26px
#define LOAD_FONT7           // 7-seg 48px (dashboard big numbers)
#define LOAD_FONT8           // large 75px (dashboard huge numbers)
