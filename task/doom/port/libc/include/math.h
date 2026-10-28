#ifndef HUBRIS_MATH_H
#define HUBRIS_MATH_H

// Doom's arithmetic is fixed point; what floating point it has left is
// the mouse's acceleration.

static inline double fabs(double x) { return __builtin_fabs(x); }

#endif
