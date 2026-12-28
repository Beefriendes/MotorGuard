// A1_CAPTURE helper kept out of the .ino on purpose: Arduino IDE 1.8 generates prototypes for .ino functions and
// cannot parse a trailing-return-type template (v0.1.1 failed to compile with "'s' was not declared in this scope").
#pragma once
#include <cstddef>
namespace a1cap {
// Interrupt-driven USB TX buffer if this Arduino core's serial class has setTxBufferSize(); compiles either way.
template<class S> auto try_tx_buffer_impl(S& s, int) -> decltype(s.setTxBufferSize(std::size_t(0)), bool()) {
    s.setTxBufferSize(16384);
    return true;
}
template<class S> bool try_tx_buffer_impl(S&, long) { return false; }
template<class S> bool try_tx_buffer(S& s) { return try_tx_buffer_impl(s, 0); }
}
