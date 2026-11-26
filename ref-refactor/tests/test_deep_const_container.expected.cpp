/* Container that iterates const pointers when const, like Cycles unique_ptr_vector. */
template<typename T> struct PtrVector {
  T *items[4] = {};
  struct ConstIterator {
    T *const *p;
    const T *operator*() const
    {
      return *p;
    }
    bool operator!=(const ConstIterator &other) const
    {
      return p != other.p;
    }
    void operator++()
    {
      p++;
    }
  };
  struct Iterator {
    T **p;
    T *operator*() const
    {
      return *p;
    }
    bool operator!=(const Iterator &other) const
    {
      return p != other.p;
    }
    void operator++()
    {
      p++;
    }
  };
  ConstIterator begin() const
  {
    return {items};
  }
  ConstIterator end() const
  {
    return {items + 4};
  }
  Iterator begin()
  {
    return {items};
  }
  Iterator end()
  {
    return {items + 4};
  }
};

struct Object {
  int flag;
};

struct Scene {
  PtrVector<Object> objects;
};

/* Non-const loop variable, would receive const pointers. */
int count_mutable(const Scene &scene)
{
  int count = 0;
  for (const Object *object : scene.objects) {
    count += object->flag;
  }
  return count;
}

/* Const loop variable works with const iteration. */
int count_const(const Scene &scene)
{
  int count = 0;
  for (const Object *object : scene.objects) {
    count += object->flag;
  }
  return count;
}
