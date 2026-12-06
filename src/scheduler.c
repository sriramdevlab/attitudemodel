/* Fixed-step multi-rate cooperative scheduler. Tasks run in registration order inside a tick;
 * that order (sensor, controller, actuator, logger, dynamics) reproduces the Simulink data flow. */
#include "mc.h"

int sched_add(Scheduler *s, const char *name, uint32_t period, uint32_t phase, TaskFn fn, void *ctx) {
    if (s->n >= SCHED_MAX_TASKS || period == 0 || fn == NULL) return -1;
    s->t[s->n].name = name; s->t[s->n].period = period; s->t[s->n].phase = phase;
    s->t[s->n].fn = fn; s->t[s->n].ctx = ctx;
    s->n++;
    return 0;
}
void sched_run_tick(const Scheduler *s, uint32_t tick) {
    for (int i = 0; i < s->n; ++i) {
        const TaskDef *t = &s->t[i];
        if (tick >= t->phase && ((tick - t->phase) % t->period) == 0) t->fn(t->ctx, tick);
    }
}
