// Compile the unchanged production decoder for native round-trip tests.
#include <ctime>
#ifdef _WIN32
// MinGW timeval.tv_sec is long, whereas time_t is 64-bit. Adapt only the
// timestamp call in this test translation unit; never alter RX parsing logic.
template<typename Seconds> static std::tm *native_frame_localtime(const Seconds *seconds) {
  const std::time_t value = static_cast<std::time_t>(*seconds);
  return std::localtime(&value);
}
#define localtime native_frame_localtime
#endif
#include "../components/ramses_esp/ramses_frame.cpp"
#ifdef _WIN32
#undef localtime
#endif
