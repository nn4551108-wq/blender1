// Simulates an external library header
struct ExternalBase {
    virtual void process(int *data, int count) = 0;
    virtual bool get_info(void *val) = 0;
    virtual ~ExternalBase() = default;
};
