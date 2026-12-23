#ifndef TEST_ZF_COMMON_HEADFILE_H
#define TEST_ZF_COMMON_HEADFILE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define __disable_irq() ((void)0)
#define __enable_irq()  ((void)0)

/* The production umbrella header also publishes these project-wide geometry
 * and odometry declarations. Keep the host syntax check aligned with it. */
#include "mecanum_config.h"
#include "App_Odometry.h"

#endif
