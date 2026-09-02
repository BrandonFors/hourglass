#include "hal.h"
#include "low_pass.h"


void low_pass_init(low_pass_t *low_pass, float alpha){
    low_pass->alpha = alpha;
}

float low_pass_step(low_pass_t *low_pass, float reading){
    low_pass->estimate = low_pass->estimate * low_pass->alpha + reading * (1-low_pass->alpha);
    return low_pass->estimate;
}