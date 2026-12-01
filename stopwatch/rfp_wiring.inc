// RFPULSE: the wiring data of the board M5Stack StopWatch:
// the pads, the sockets and the I2C buses that the radio and bus apps show. libs/rfpulse/rfp_board.c includes
// this file (BOARD_RFP_WIRING of board_caps.h); the facts come from the M5Stack docs (the EXT 2.54 bus).
// THE 2 x 7 SOCKET ON THE BACK (the pin numbers of the M5Stack docs; odd pins in the first row):
//   1 3V3     3 TX (GPIO43)   5 RX (GPIO44)   7 GPIO9   9 GPIO0 (BOOT)   11 GND   13 (no pin)
//   2 GPIO3   4 GPIO4         6 GPIO5         8 GPIO6   10 GPIO7         12 GPIO8  14 BAT (5 V IN on the v1.0 boards)
// Pins 3 and 5 are UART0 while the pin 1 of the M5IOE1 is low (the default of TFN OS); high = USB.
// GPIO0 and GPIO3 are strapping pins: no module on them. Pin 14: never connect a battery on a v1.0 board.
static const rfp_pad_t PADS[] = {
        {"3V3", V}, {"TX", O}, {"RX", O}, {"9", O}, {"0", O}, {"G", G}, {"-", O},
        {"3", O},   {"4", O},  {"5", D},  {"6", O}, {"7", O}, {"8", O}, {"BAT", O},
};
static const rfp_conn_t CONN = {RFP_SHAPE_J9,
                                {"THE SOCKET ON THE BACK", "השקע בגב"},
                                {"2 x 7 PINS, PIN 1 = 3V3", "2 x 7 פינים, פין 1 = 3V3"},
                                2,
                                7,
                                PADS,
                                5,
                                "5",
                                -1,
                                ""};
// the infrared modules: DATA GPIO6, TX GPIO7 (the RF receiver can stay on GPIO5)
static const rfp_pad_t PADS_IR[] = {
        {"3V3", V}, {"TX", O}, {"RX", O}, {"9", O}, {"0", O}, {"G", G}, {"-", O},
        {"3", O},   {"4", O},  {"5", O},  {"6", D}, {"7", T}, {"8", O}, {"BAT", O},
};
static const rfp_conn_t CONN_IR = {RFP_SHAPE_J9,
                                   {"THE SOCKET ON THE BACK", "השקע בגב"},
                                   {"2 x 7 PINS, PIN 1 = 3V3", "2 x 7 פינים, פין 1 = 3V3"},
                                   2,
                                   7,
                                   PADS_IR,
                                   6,
                                   "6",
                                   7,
                                   "7"};
// a serial device: RX = pin 5 (GPIO44), TX = pin 3 (GPIO43), GND pin 11
static const rfp_pad_t PADS_UART[] = {
        {"3V3", O}, {"TX", T}, {"RX", R}, {"9", O}, {"0", O}, {"G", G}, {"-", O},
        {"3", O},   {"4", O},  {"5", O},  {"6", O}, {"7", O}, {"8", O}, {"BAT", O},
};
static const rfp_conn_t CONN_UART = {RFP_SHAPE_J9,
                                     {"THE SOCKET ON THE BACK", "השקע בגב"},
                                     {"2 x 7 PINS, PIN 1 = 3V3", "2 x 7 פינים, פין 1 = 3V3"},
                                     2,
                                     7,
                                     PADS_UART,
                                     44,
                                     "RX",
                                     43,
                                     "TX"};
// the bus of the system (inside the board: SDA 47, SCL 48) and a free bus on the socket (SDA GPIO8, SCL GPIO9)
static const rfp_chip_t CHIPS0[] = {
        {0x6E, "M5PM1 (THE POWER CHIP)"},
        {0x4F, "M5IOE1 (THE IO EXPANDER)"},
        {0x15, "CST820 (THE TOUCH)"},
        {0x5A, "CST9217 (THE TOUCH)"},
        {0x18, "ES8311 (THE SOUND CODEC)"},
        {0x68, "BMI270 (THE IMU)"},
        {0x32, "RX8130 (THE CLOCK)"},
        {0x50, "NFC"},
        {0, NULL},
};
static const rfp_chip_t CHIPS_NONE[] = {{0, NULL}};
static const rfp_pad_t PADS_I2C1[] = {
        {"3V3", V}, {"TX", O}, {"RX", O}, {"9", SC}, {"0", O}, {"G", G},  {"-", O},
        {"3", O},   {"4", O},  {"5", O},  {"6", O},  {"7", O}, {"8", SD}, {"BAT", O},
};
static const rfp_i2c_t I2C[] = {
        {{"THE INTERNAL BUS", "האפיק הפנימי"},
         {RFP_SHAPE_NONE,
          {"INSIDE THE BOARD", "בתוך הלוח"},
          {"SDA GPIO47, SCL GPIO48", "SDA GPIO47, SCL GPIO48"},
          0,
          0,
          NULL,
          47,
          "",
          48,
          ""},
         0,
         true,
         CHIPS0},
        {{"THE SOCKET ON THE BACK", "השקע בגב"},
         {RFP_SHAPE_J9,
          {"THE SOCKET ON THE BACK", "השקע בגב"},
          {"SDA PIN 12 (GPIO8), SCL PIN 7 (GPIO9)", "SDA פין 12 (GPIO8), SCL פין 7 (GPIO9)"},
          2,
          7,
          PADS_I2C1,
          8,
          "8",
          9,
          "9"},
         1,
         false,
         CHIPS_NONE},
};
