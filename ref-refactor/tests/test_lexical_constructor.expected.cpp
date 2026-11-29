#include <memory>

struct Data {
  int value;
};

class Scope {
 public:
  explicit Scope(const Data &data) : value(data.value) {}
  int value;
};

/* Constructed in inactive code, edited as text. */
static int construct(Data &data)
{
#if 0
  Scope scope(data);
  std::unique_ptr<Scope> other = std::make_unique<Scope>(data);
  Scope *pointer;
#endif
  Scope scope(data);
  return scope.value;
}

int main()
{
  Data data = {};
  return construct(data);
}
