struct Device {
  int id;
};

/* Non-template base, initialized from a template constructor. */
struct Memory {
  Memory(const Device *device, int size) : device(device), size(size) {}
  const Device *device;
  int size;
};

struct MutableMemory {
  MutableMemory(Device *device) : device(device) {}
  Device *device;
};

template<typename T> struct Vector : public Memory {
  Vector(const Device *device, int size) : Memory(device, size) {}
};

template<typename T> struct MutableVector : public MutableMemory {
  MutableVector(Device *device) : MutableMemory(device) {}
};

void caller()
{
  Device device = {1};
  Vector<float> a(&device, 4);
  MutableVector<float> b(&device);
  (void)a;
  (void)b;
}
