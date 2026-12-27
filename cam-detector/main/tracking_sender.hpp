#pragma once
#include "tracking.hpp"
namespace tracking_sender {
bool start();
void offer(const tracking::Result& result);
}
