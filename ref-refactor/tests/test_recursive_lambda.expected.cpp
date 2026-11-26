void deep_lambda() {
    int a = 0;
    auto l1 = [a](){};
    auto l2 = [l1](){};
    auto l3 = [l2](){};
    auto l4 = [l3](){};
    auto l5 = [l4](){};
}
