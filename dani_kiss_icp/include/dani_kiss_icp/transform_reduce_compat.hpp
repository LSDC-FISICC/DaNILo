// std::transform_reduce (C++17 <numeric>) for libstdc++ older than GCC 9.1.
// KISS-ICP core/Registration.cpp calls the sequential overload
//   transform_reduce(first, last, init, reduce, transform)
// inside a TBB parallel_reduce. When the compiler lacks it (e.g. GCC 7/8 on a Jetson),
// CMakeLists.txt compiles a copy of Registration.cpp that calls this one instead.
#pragma once

#include <utility>

namespace dani_compat {

template <class InputIt, class T, class BinaryOp, class UnaryOp>
T transform_reduce(InputIt first, InputIt last, T init, BinaryOp reduce, UnaryOp transform) {
  for (; first != last; ++first) {
    init = reduce(std::move(init), transform(*first));
  }
  return init;
}

}  // namespace dani_compat
