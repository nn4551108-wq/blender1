struct S { int x; };
S g_s;

// Candidate: returns address of global.
S& get_global() {
  return g_s;
}

// Not candidate: returns nullptr.
S* get_null() {
  return nullptr;
}

void user() {
  // Not candidate: reassigned (so stays S*).
  const S* p = &get_global();
  p = nullptr; 
  
  // Usage of function call directly.
  int v = get_global().x;
}