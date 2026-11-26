
#include <cstdint>
#include <new>

namespace blender {

template <typename T>
struct StackChunk {
  T *begin;
  T *capacity_end;
  StackChunk *above;
  StackChunk *below;
};

template <typename T>
class Stack {
 public:
  StackChunk<T> *top_chunk_;

  void activate_next_chunk(int64_t size) {
    char *data_buffer = new char[size];
    
    // Mimic the logic in BLI_stack.hh
    // 1. data_buffer usage in static_cast
    StackChunk<T> *new_chunk = reinterpret_cast<StackChunk<T> *>(data_buffer);
    
    // 2. data_buffer usage again
    new_chunk->begin = static_cast<T *>(static_cast<void*>(data_buffer));
    
    // 3. new_chunk mutation
    new_chunk->capacity_end = new_chunk->begin + 10;
    new_chunk->above = nullptr;
    new_chunk->below = top_chunk_;
    
    // 4. top_chunk_ mutation (if applicable)
    if (top_chunk_) {
        top_chunk_->above = new_chunk;
    }
  }
};

struct ComputeContext {};

void test() {
    Stack<const ComputeContext*> stack;
    stack.activate_next_chunk(100);
}

}
