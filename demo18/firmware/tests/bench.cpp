// Interactive hardware surrogate. One request/response per line. Only
// @-commands are intercepted; the sketch parses all others itself.
#include <sstream>
#include "../controller.cpp"
#include "../firmware.ino"

static int ticks(int ch) {
  const uint8_t *p=Wire.data+6+4*ch;
  return p[3]&16 ? 0 : (int(p[3])<<8)|p[2];
}

int main() {
  setup();
  std::string line;
  while (std::getline(std::cin,line)) {
    if (line.empty()) continue;
    if (line[0]!='@') {
      Serial.in=line+"\n";
      while (Serial.available()) loop();
      continue;
    }
    std::istringstream args(line);
    std::string key;
    args>>key;
    if (key=="@STEP") {
      int dt, l, r;
      if (!(args>>dt>>Wire.inputs[0]>>Wire.inputs[1]>>Wire.inputs[2]>>l>>r)
          || dt<0 || dt>60000) return 2;
      // Interpolate the encoder increments rather than jumping both counters
      // at packet boundaries. No wall clock or sleeps are involved.
      const int l0=encL, r0=encR;
      if (!dt) { encL=l; encR=r; loop(); }
      for (int t=1;t<=dt;++t) {
        ++timeMs;
        encL=l0+(l-l0)*t/dt;
        encR=r0+(r-r0)*t/dt;
        loop();
      }
    } else if (key=="@MISSING") {
      if (!(args>>Wire.pcaMissing>>Wire.adcMissing)) return 2;
    } else if (key=="@OUTPUT") {
      std::cout<<"OUT "<<pins[PWM_L]<<" "<<pins[PWM_R]<<" "<<ticks(4)<<" "
               <<ticks(8)<<" "<<ticks(6)<<" "<<ticks(11)<<std::endl;
      continue;
    } else return 2;
    std::cout<<"OK"<<std::endl;
  }
}
