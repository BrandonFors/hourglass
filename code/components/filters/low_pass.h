#ifndef LOW_PASS_H
#define LOW_PASS_H

typedef struct{
    // alpha used within low pass filter computation
    // higher alpha favors current measurement, lower alpha favors previous estimate
    float alpha;
    // holds the estimate produced by the filter
    float estimate;
} low_pass_t;
void low_pass_init(low_pass_t *low_pass, float alpha);
float low_pass_step(low_pass_t *low_pass, float reading);

#endif