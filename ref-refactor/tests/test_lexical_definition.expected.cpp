struct Data {
  int value;
};

class Manager {
 public:
  void update(Data &data) const;
  int count = 0;
};

#define WITH_FEATURE 1

#if WITH_FEATURE
void Manager::update(Data &data) const
{
  data.value = count;
}
#else
/* Stub when the feature is disabled. */
void Manager::update(Data & /*data*/) const {}
#endif

int main()
{
  Data data = {};
  Manager manager;
  manager.update(data);
  return data.value;
}
