/*
    diag_counters.c
*/
#include "diag_counters.h"
#include <string.h>

Diag_t diag = {0};

void diagResetCounters(void) {
    memset(&diag, 0, sizeof(diag));
}
