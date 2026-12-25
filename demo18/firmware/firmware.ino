// Arduino Uno • single-run bench controller. No motion on boot.
// The implementation is ordinary C++ so the same loop runs in the bench tests.
void controllerSetup();
void controllerLoop();

void setup() { controllerSetup(); }
void loop() { controllerLoop(); }
