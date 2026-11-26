struct Device {
  int x;
};

struct Progress {
  int y;
};

/* Member initializers: stored as const pointer, bound to non-const reference member. */
struct Eval {
  Eval(const Device &device, Progress &progress, Device *other)
      : device_(&device), progress_(progress), other_(other), x_(device.x)
  {
  }
  const Device *device_;
  Progress &progress_;
  Device *other_;
  int x_;
};

void caller()
{
  Device device = {1};
  Progress progress = {2};
  Eval eval(device, progress, &device);
  (void)eval;
}
