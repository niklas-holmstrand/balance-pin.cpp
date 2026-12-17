/*
 * Interface to the rotary encoder AS5048a
 */


//
// Determine magnetic field strenght by reading AGC and some other flags
//
void as5048Init();

//
// Determine magnetic field strenght by reading AGC and some other flags
//
uint16_t readDiagnostics();

//
// Read raw 14-bit integer angle
//
uint16_t readAngleRaw();

//
// Read angle incl offset for magnet rotational position
//
float readAngleDeg();

