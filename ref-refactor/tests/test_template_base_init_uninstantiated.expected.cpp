/* Base class initializers in class templates are only resolved in instantiations. */
struct State {
  int x;
};

class Base {
 protected:
  State *state;
  Base(State *state) : state(state) {}
};

class OneTexture : public Base {
 public:
  OneTexture(State *state) : Base(state) {}
  int get() const
  {
    return state->x;
  }
};

/* Never instantiated. */
template<int N> class Tiles : public Base {
 public:
  Tiles(State *state) : Base(state) {}
};

int test(State &state)
{
  return OneTexture(&state).get();
}
