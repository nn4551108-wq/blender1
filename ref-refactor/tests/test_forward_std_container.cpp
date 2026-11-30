/* Arguments forwarded into standard containers keep their type. */
#include <map>
#include <string>
#include <unordered_map>

struct Scope {
  std::string identifier;
};

Scope *add(std::unordered_map<std::string, Scope *> &scopes, Scope &sym)
{
  return scopes.try_emplace(sym.identifier, &sym).first->second;
}

Scope *add_map(std::map<std::string, Scope *> &scopes, Scope &sym)
{
  return scopes.emplace(sym.identifier, &sym).first->second;
}

Scope *test(Scope &sym)
{
  std::unordered_map<std::string, Scope *> scopes;
  std::map<std::string, Scope *> map;
  add_map(map, sym);
  return add(scopes, sym);
}
