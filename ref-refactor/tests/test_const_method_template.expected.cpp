struct Flags {
  int bits = 0;
  void set(int bit)
  {
    bits |= bit;
  }
};

/* Member function template: "this" is shared with instantiations. */
struct Node {
  Flags modified;
  int value = 0;

  template<typename T> void set_if_different(T v)
  {
    if (value != int(v)) {
      modified.set(1);
    }
  }

  template<typename T> bool equals(T v) const
  {
    return value == int(v);
  }
};

/* Class template: dependent calls to members through implicit "this". */
template<typename T> struct Map {
  int count = 0;

  void used(const T *data)
  {
    count += (data != nullptr);
  }

  bool update(T *data)
  {
    used(data);
    return true;
  }

  int size() const
  {
    return count;
  }
};

void caller()
{
  Node node;
  node.set_if_different(1.0f);
  node.equals(2);
  Map<int> map;
  int x = 0;
  map.update(&x);
  map.size();
}
