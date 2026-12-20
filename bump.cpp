#include "bump.h"

namespace bump {

volatile bool enabled = false;

void begin() {
  pinMode(A0, INPUT_PULLUP);
  enabled = true;
}

} // namespace bump
