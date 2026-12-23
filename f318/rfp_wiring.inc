// RFPULSE: the wiring data of the board Guition JC3636F318:
// the pads, the sockets and the I2C buses that the radio and bus apps show. libs/rfpulse/rfp_board.c includes
// this file (BOARD_RFP_WIRING of board_caps.h); the facts come from docs/headers.md.
// the JC3636F318: no pins for a module; the bus of the codec (SDA 42, SCL 43) is the main bus, the touch chip and the
// motor driver are on a second one (SDA 10, SCL 11)
static const rfp_conn_t CONN = {RFP_SHAPE_NONE,
                                {"NO CONNECTOR", "אין מחבר"},
                                {"THIS BOARD HAS NO PINS FOR A MODULE", "ללוח הזה אין פינים למודול"},
                                0,
                                0,
                                NULL,
                                -1,
                                "",
                                -1,
                                ""};
#define CONN_IR   CONN
#define CONN_UART CONN
static const rfp_chip_t CHIPS0[] = {
        {0x10, "ES8389 (THE CODEC)"},
        {0, NULL},
};
static const rfp_i2c_t I2C[] = {
        {{"THE INTERNAL BUS", "האפיק הפנימי"},
         {RFP_SHAPE_NONE,
          {"INSIDE THE BOARD", "בתוך הלוח"},
          {"SDA GPIO42, SCL GPIO43", "SDA GPIO42, SCL GPIO43"},
          0,
          0,
          NULL,
          42,
          "",
          43,
          ""},
         0,
         true,
         CHIPS0},
};
