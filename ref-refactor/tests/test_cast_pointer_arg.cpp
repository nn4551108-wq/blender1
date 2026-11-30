/* Pointer casts passed to a parameter that becomes a reference. */
struct ListBase {
  void *first;
};

template<typename T> struct ListBaseT {
  T *first;
};

struct Reader {
  int count;
};

void read_list(Reader *reader, int size, ListBase *list)
{
  reader->count += size;
  list->first = nullptr;
}

template<typename F> void read_list(Reader *reader, int size, ListBase *list, F fn)
{
  reader->count += size + fn();
  list->first = nullptr;
}

/* Dependent call, resolved by name. */
template<typename T> void read_list(Reader *reader, ListBaseT<T> *list)
{
  read_list(reader, sizeof(T), reinterpret_cast<ListBase *>(list), [&]() { return int(sizeof(T)); });
}

void read_list_plain(Reader *reader, ListBaseT<int> *list)
{
  read_list(reader, 4, reinterpret_cast<ListBase *>(list));
}

void test(Reader &reader, ListBaseT<int> &list)
{
  read_list(&reader, &list);
  read_list_plain(&reader, &list);
}
