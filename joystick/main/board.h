/* ESP32-C3 pin map (docs/DESIGN.md section 10, wiring sheets 11c / 11d). Strap pins 2/8/9
 * and the ROM-log UART0 (GPIO20/21) are deliberately unused. */
#ifndef BOARD_H
#define BOARD_H
#define PIN_LED        0   /* WS2812 data */
                           /* GPIO1 was the mode button: free */
#define PIN_BUTTON     3   /* the one button on top of the stick, where the grip switch was: the contact also closes the
                            * receiver's own line. Through 10 k, internal pull-down: high = pressed */
#define PIN_HX_SCK     4   /* shared SCK of both HX711 */
#define PIN_HX_A_DT    5   /* DOUT cell A */
#define PIN_HX_B_DT    10  /* DOUT cell B */
#define PIN_UART_RX    6   /* UART1 RX <- AI-64 P8_18 */
#define PIN_UART_TX    7   /* UART1 TX -> AI-64 P8_17 */
#define JOY_UART       UART_NUM_1
#define JOY_BAUD       115200
#endif
