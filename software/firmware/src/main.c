#include "app/application.h"
#include "board/timebase.h"

int main(void)
{
    bool ready = application_initialize();

    for (;;)
    {
        if (ready)
        {
            application_service();
        }
        timebase_idle();
    }
}
