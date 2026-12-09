#include <assert.h>
#include "../User/foc_can_feedback.h"

int main(void)
{
    foc_feedback_cache_t c = {0};
    const uint8_t fast[8] = {0x30, 0xf8, 0x85, 0xff, 0xff, 0xff, 0xe7, 0xe0};
    uint8_t state[8] = {5, 2, 3, 0, 2, 0, 0x88, 0x13};
    assert(!foc_feedback_receive(&c, 0, fast, 0));
    assert(!foc_feedback_receive(&c, 1, state, 1));
    assert(foc_feedback_receive(&c, 0, fast, 2));
    assert(c.sample.rpm_x10 == -123 && c.sample.iq_ma == -4000);
    assert(c.sample.ilimit_ma == 5000 && c.sample.applied_control_sequence == 65535);
    assert(!foc_feedback_receive(&c, 0, fast, 101));
    state[0] = 4;
    assert(!foc_feedback_receive(&c, 1, state, 102));
    assert(!foc_feedback_receive(&c, 0, fast, 103));
    return 0;
}
