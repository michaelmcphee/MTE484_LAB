#ifndef CONFIG_H
#define CONFIG_H

// Pins
const int MOT_PIN    = A0;   // motor gear angle sensor
const int BALL_PIN   = A1;   // ball position sensor

// Timing
const int   CONTROL_INTERVAL_MS = 1;

// Gear angle: rad = M_THETA * reading + OFFSET_THETA (Lab 1c)
const double M_THETA      = -3.464482414633648e-04f;
const double OFFSET_THETA =  1.489727438292469f;

// Ball position: m = M_Y * reading + OFFSET_Y (Lab 2e)
const double M_Y      =  2.443047606934512e-05f;
const double OFFSET_Y = -0.016192042846546f;

const float FILTER_ALPHA = 0.25f;

// Motor stiction offsets with beam attached (Lab 2d)
const float STICTION_CW  = -0.05f;
const float STICTION_CCW =  0.40f;

// Ball stiction offset on the gear angle (Lab 3e)
const float STICTION_BEAM_LOW  = 0.08f;   // rad, at the 0.10 m level
const float STICTION_BEAM_HIGH = 0.10f;   // rad, at the 0.25 m level

// Ball position reference (m)
const float Y_LOW  = 0.10f;
const float Y_HIGH = 0.25f;
const unsigned long HALF_PERIOD_MS = 15000;   // 30 s period, 50% duty

// Safety limit and gear angle saturator
const float THETA_LIMIT     = 0.8f;   // motor off beyond this angle (rad)
const float THETA_REF_LIMIT = 0.7f;   // limit on theta_ref (rad)

// Inner controller D1(z) = (n1i z + n0i) / (m1i z + m0i)
// Forward Euler, T = 0.001 s. Values from MATLAB (format long).
const double n1i = -3.462970705995644;
const double n0i =  3.317894430084641;

const double m1i =  1.000000000000000;
const double m0i = -0.972000000000000;

// Outer controller D2(z) = (n3o z^3 + n2o z^2 + n1o z + n0o) / (m3o z^3 + m2o z^2 + m1o z + m0o)
// Forward Euler, T = 0.001 s. Poles: -0.4 +/- j0.1315, -2.5, -5, -10.
// Values from MATLAB (format long).
const double n3o =  0.000000000000000;
const double n2o = -0.672367610667031;
const double n1o =  1.344343167508085;
const double n0o = -0.671975632055217;

const double m3o =  1.000000000000000;
const double m2o = -2.981700000000000;
const double m1o =  2.963501677285318;
const double m0o = -0.981801677285319;

// Log every 5th tick (5 ms)
const int LOG_DECIMATION = 5;

#endif