
#ifndef METRICS_H
#define METRICS_H

#include <stdint.h>
#include "../LibMsg/RobotMsgs.h"



#define METRICS_TICKS_PER_REV 360

/* Convert delta encoder ticks to wheel RPM (left/right). */
velocity_msg_t metrics_ticksToRPM(encoder_ticks_t deltaTicks,
								  int64_t period_us);


#endif /* METRICS_H */
