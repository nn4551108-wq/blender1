template <typename T>
class Stack {
public:
  struct Chunk {
    T *begin;
  };

  void push(const T &value) const {
    void *data_buffer = nullptr;
    Chunk &new_chunk = *new Chunk();
    new_chunk.begin = static_cast<T *>(data_buffer);
  }
};

void test_stack() {
  Stack<int> s;
  s.push(10);
}
