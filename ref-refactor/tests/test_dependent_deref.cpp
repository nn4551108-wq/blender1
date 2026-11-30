/* Overloaded operators on "this" in templates are resolved in instantiations. */
template<typename T> class Result {
 public:
  T value_;

  T &operator*()
  {
    return value_;
  }
  const T &operator*() const
  {
    return value_;
  }

  template<typename U = T> T *operator->()
  {
    T &value = **this;
    return &value;
  }
  template<typename U = T> const T *operator->() const
  {
    const T &value = **this;
    return &value;
  }
};

struct Info {
  int version;
};

int test(Result<Info> &result)
{
  result->version = 1;
  return result->version;
}
