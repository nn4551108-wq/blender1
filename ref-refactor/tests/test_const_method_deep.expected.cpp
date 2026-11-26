#include <memory>

struct Chunk {
  int size;
  Chunk *above;
};

/* Methods modifying data owned through pointers are not const. */
struct Stack {
  Chunk *top = nullptr;
  std::unique_ptr<Chunk> owned;
  int &count_ref;

  explicit Stack(int &count) : count_ref(count) {}

  void link(Chunk *chunk)
  {
    top->above = chunk;
  }

  void grow()
  {
    owned->size++;
  }

  void increment()
  {
    count_ref++;
  }

  int top_size() const
  {
    return top->size + owned->size + count_ref;
  }
};
