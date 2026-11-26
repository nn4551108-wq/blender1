
// Mocking the types
struct wmOperatorType {
  void* custom_data;
};

// Original signature: void WM_operatortype_append(void (*opfunc)(wmOperatorType *ot));
// New signature expected: void WM_operatortype_append(void (*opfunc)(wmOperatorType &ot));

using OpFunc = void (*)(wmOperatorType *ot);

void WM_operatortype_append(void (*opfunc)(wmOperatorType *ot));

// Callback implementation
void my_op_func(wmOperatorType *ot) {
  ot->custom_data = (void*)1;
}

void register_things() {
  WM_operatortype_append(my_op_func);
}
