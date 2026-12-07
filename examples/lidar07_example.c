#include "lidar07.h"
#include "cybsp.h"


int main(void)
{
    cybsp_init();

    const lidar07_config_t lidar_cfg = {.channel   = LIDAR07_0_UART_HW};

    lidar07_t *test_lidar;
    lidar07_err_t status = lidar07_init(&lidar_cfg, &test_lidar);

    if (status != LIDAR07_OK) {
        CY_ASSERT(0);
    }

    uint16_t distance_mm = 0xFFFF;

    // distance passed by pointer
    // make sure to check status! distance only got updated
    // if status == LIDAR07_OK
    status = lidar07_get_distance(test_lidar, &distance_mm);
}