struct bContext {};

namespace UI {
  using ButtonHandleFunc = void (*)(bContext &C);
  
  struct Button {
    ButtonHandleFunc func;
  };
  
  void callback_exec(ButtonHandleFunc cb, bContext *C) {
    cb(*C);
  }
}

// 1. Function assigned to variable
void my_callback_var(const bContext &C) {}

// 2. Function passed as argument
void my_callback_arg(const bContext &C) {}

// 3. Function assigned to struct member
void my_callback_struct(const bContext &C) {}

// 4. Function in namespace
namespace User {
  void my_callback_ns(const bContext &C) {}
}

void test_execution() {
  bContext *C = nullptr;

  // Case 1: Variable assignment
  UI::ButtonHandleFunc cb = my_callback_var;
  cb(*C);

  // Case 2: Argument passing
  UI::callback_exec(my_callback_arg, C);

  // Case 3: Struct member
  UI::Button btn;
  btn.func = my_callback_struct;
  btn.func(*C);

  // Case 4: Namespace function
  UI::ButtonHandleFunc cb_ns = User::my_callback_ns;
  cb_ns(*C);

  // Case 5: Lambda
  auto lambda = [](const bContext &C) { };
  UI::ButtonHandleFunc cb_lambda = lambda;
  cb_lambda(*C);
  
  // Case 6: Lambda passed as arg
  UI::callback_exec([](const bContext &C) {}, C);
}