#ifndef APP_APPLICATION_H
#define APP_APPLICATION_H

#include <stdbool.h>

/* Set startup output levels, then initialize timed devices. If the timebase
 * cannot start, leave the outputs at their startup levels and return false. */
bool application_initialize(void);

/* Give each enabled device one opportunity to advance after a successful init. */
void application_service(void);

#endif
