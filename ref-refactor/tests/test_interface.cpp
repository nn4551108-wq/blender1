struct Context { int x; };
struct Op {};

struct Interface {
  void (*exec)(Context *C, Op *op);
};

// Candidate for interface refactoring
void my_exec(Context *C, Op *op) {
  // Usage
}

void register_op(Interface *ot) {
  ot->exec = my_exec;
}

void call_exec(Interface *ot, Context *C, Op *op) {
  // Indirect call
  if (ot->exec) ot->exec(C, op);
  
  // Direct call to implementation (should be updated to use reference)
  my_exec(C, op);
}

Context g_context;
Context* get_context() { return &g_context; }

void force_refactor_get_context() {
  get_context()->x = 1;
}

// Case A(B()) where both are candidates
void nested_call(Interface *ot, Op *op) {
  ot->exec(get_context(), op);
  
  // Direct call: should become my_exec(get_context(), *op)
  my_exec(get_context(), op);
}