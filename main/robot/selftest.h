/**
 * selftest -- runs on the robot itself (console key 't').
 *
 * Unit tests of the pure control / navigation / vision functions with made-up
 * inputs, a simulated GPS waypoint mission, and an end-to-end check of the
 * phone API through the local network stack. Nothing here drives a motor:
 * the tests refuse to run unless the motor backend is the simulation.
 * Results are printed as lines "TEST <name> PASS|FAIL <detail>".
 */
#pragma once
void selftest_start(void);
bool selftest_running(void);
