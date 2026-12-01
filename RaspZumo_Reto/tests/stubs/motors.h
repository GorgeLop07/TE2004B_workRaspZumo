/* Host stub of the Pololu motors API: records the last command. */
#ifndef STUB_MOTORS_H
#define STUB_MOTORS_H
extern int stub_left, stub_right;
void motors_set_speeds(int l, int r);
#endif
