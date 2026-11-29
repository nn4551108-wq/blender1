struct Data {
  int value;
};

class Manager {
 public:
  void update(Data &data) const;
  int count = 0;
};

class Holder {
 public:
  Holder(const Data &data);
  int value;
};

#define WITH_FEATURE 1

#if WITH_FEATURE
void Manager::update(Data &data) const
{
  data.value = count;
}
Holder::Holder(const Data &data) : value(data.value) {}
#else
/* Stub when the feature is disabled. */
void Manager::update(Data & /*data*/) const {}
Holder::Holder(const Data & /*data*/) : value(0) {}
#endif

int main()
{
  Data data = {};
  Manager manager;
  manager.update(data);
  Holder holder(data);
  return data.value;
}
