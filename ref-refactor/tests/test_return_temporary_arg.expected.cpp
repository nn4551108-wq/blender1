#include <memory>
#include <string>
#include <vector>

struct Loader {
  explicit Loader(const std::string &name) : name(name) {}
  std::string name;
};

struct Image {
  std::unique_ptr<Loader> loader;
};

struct ImageManager {
  Image &add_image(std::unique_ptr<Loader> &&loader);
  std::vector<std::unique_ptr<Image>> images;
};

Image &ImageManager::add_image(std::unique_ptr<Loader> &&loader)
{
  images.push_back(std::make_unique<Image>());
  images.back()->loader = std::move(loader);
  return *images.back().get();
}

static int use(ImageManager &manager)
{
  /* Temporaries in the arguments wrap the call in ExprWithCleanups. */
  const Image *image = &manager.add_image(std::make_unique<Loader>("a"));
  manager.add_image(std::make_unique<Loader>("b"));
  return int(image->loader->name.size());
}

int main()
{
  ImageManager manager;
  return use(manager);
}
