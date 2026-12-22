#ifndef DEBUG_UART_H_
#define DEBUG_UART_H_

#include <stdbool.h>

bool debug_uart_busy(void);
bool debug_uart_printf(const char *format, ...);
void debug_uart_task(void);

#endif /* DEBUG_UART_H_ */
