#include "clang/AST/ASTConsumer.h"
#include "clang/AST/RecursiveASTVisitor.h"
#include "clang/ASTMatchers/ASTMatchFinder.h"
#include "clang/ASTMatchers/ASTMatchers.h"
#include "clang/Analysis/Analyses/Dominators.h"
#include "clang/Analysis/CFG.h"
#include "clang/Frontend/CompilerInstance.h"
#include "clang/Frontend/FrontendActions.h"
#include "clang/Index/USRGeneration.h"
#include "clang/Lex/Lexer.h"
#include "clang/Rewrite/Core/Rewriter.h"
#include "clang/Tooling/CommonOptionsParser.h"
#include "clang/Tooling/Core/Replacement.h"
#include "clang/Tooling/Tooling.h"
#include "llvm/Support/CommandLine.h"
#include "llvm/Support/FileSystem.h"
#include "llvm/Support/Path.h"
#include "llvm/Support/ThreadPool.h"
#include "llvm/Support/Threading.h"
#include "llvm/Support/raw_ostream.h"
#include <algorithm>
#include <atomic>
#include <fstream>
#include <iostream>
#include <map>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <vector>

using namespace clang;
using namespace clang::ast_matchers;
using namespace clang::tooling;

static llvm::cl::OptionCategory ToolCategory("const-ref-refactor options");
static llvm::cl::opt<std::string> Mode("mode",
                                       llvm::cl::desc("Mode: scan, analyze or refactor"),
                                       llvm::cl::cat(ToolCategory),
                                       llvm::cl::init("analyze"));

static llvm::cl::opt<bool> Verbose("verbose",
                                   llvm::cl::desc("Enable verbose logging"),
                                   llvm::cl::cat(ToolCategory),
                                   llvm::cl::init(false));

static llvm::cl::opt<int> Jobs("j",
                               llvm::cl::desc("Number of parallel jobs"),
                               llvm::cl::cat(ToolCategory),
                               llvm::cl::init(0));

static llvm::cl::opt<bool> InterfaceOnly(
    "interface-only",
    llvm::cl::desc("Only refactor interfaces specified in refactor_interfaces.txt"),
    llvm::cl::cat(ToolCategory),
    llvm::cl::init(false));

static llvm::cl::list<std::string> TargetType(
    "target-type",
    llvm::cl::desc("Only auto-detect pointers of these types"),
    llvm::cl::cat(ToolCategory));

static llvm::cl::opt<bool> EnableConst(
    "enable-const",
    llvm::cl::desc("Enable const correctness analysis"),
    llvm::cl::cat(ToolCategory),
    llvm::cl::init(true));

static llvm::cl::opt<bool> EnablePtrToRef(
    "enable-ptr-to-ref",
    llvm::cl::desc("Enable pointer to reference refactoring analysis"),
    llvm::cl::cat(ToolCategory),
    llvm::cl::init(true));

static std::string InitialCWD;
static std::mutex ReplacementsMutex;
static std::mutex AddressTakenMutex;
static std::mutex SaveCandidateMutex;

static const unsigned ReturnIndex = ~0U;
static const unsigned LocalIndex = ~0U - 1;

static std::set<std::string> TargetFiles;
static std::vector<std::string> IgnorePatterns;

bool globMatch(StringRef P, StringRef S)
{
  if (P.empty()) {
    return S.empty();
  }
  if (P[0] == '*') {
    while (!P.empty() && P[0] == '*') {
      P = P.drop_front();
    }
    if (P.empty()) {
      return true;
    }
    size_t i = 0;
    while (i < S.size()) {
      if (globMatch(P, S.substr(i))) {
        return true;
      }
      i++;
    }
    return false;
  }
  if (S.empty()) {
    return false;
  }
  if (P[0] == S[0]) {
    return globMatch(P.drop_front(), S.drop_front());
  }
  return false;
}

void loadIgnorePatterns()
{
  llvm::SmallString<128> Path(InitialCWD);
  llvm::sys::path::append(Path, "ref-refactor", "ignore_functions.txt");

  std::ifstream file(Path.c_str());
  if (!file.is_open()) {
    return;
  }
  std::string line;
  while (std::getline(file, line)) {
    if (!line.empty()) {
      IgnorePatterns.push_back(line);
    }
  }
}

bool shouldIgnore(const std::string &usr, const std::string &name)
{
  for (const auto &pat : IgnorePatterns) {
    if (globMatch(pat, usr) || globMatch(pat, name)) {
      return true;
    }
  }
  return false;
}

bool shouldProcess(SourceManager &SM, SourceLocation Loc)
{
  if (SM.isInMainFile(Loc)) {
    return true;
  }
  /* Also process functions in header files that are in the target file set. */
  if (Loc.isValid()) {
    StringRef Filename = SM.getFilename(SM.getSpellingLoc(Loc));
    if (!Filename.empty()) {
      SmallString<256> AbsPath(Filename);
      llvm::sys::fs::make_absolute(AbsPath);
      llvm::sys::path::remove_dots(AbsPath, true);
      if (TargetFiles.count(std::string(AbsPath.str()))) {
        return true;
      }
    }
  }
  return false;
}

std::string getClangResourceDir()
{
  std::string result;
  FILE *pipe = popen("clang -print-resource-dir", "r");
  if (!pipe) {
    return "";
  }
  char buffer[128];
  while (fgets(buffer, sizeof(buffer), pipe) != nullptr) {
    result += buffer;
  }
  pclose(pipe);
  size_t last = result.find_last_not_of(" \n\r\t");
  if (last != std::string::npos) {
    result = result.substr(0, last + 1);
  }
  return result;
}

// --- Common ---

struct Candidate {
  std::string USR;
  unsigned ParamIndex;

  bool operator<(const Candidate &other) const
  {
    if (USR != other.USR) {
      return USR < other.USR;
    }
    return ParamIndex < other.ParamIndex;
  }
};

std::set<Candidate> Candidates;
std::set<Candidate> ConstCandidates;
std::map<std::string, Replacements> GlobalReplacements;
static std::set<std::string> FunctionsWithAddressTaken;
static std::map<std::string, std::vector<unsigned>> InterfaceRefactors;

static std::map<std::string, std::set<unsigned>> CandidateSuffixes;

static std::mutex CallAnalysisMutex;
static std::set<std::pair<std::string, unsigned>> ParamUnsafe;
static std::set<std::pair<std::string, unsigned>> ParamHasSafeCall;

std::string getFilePath(const std::string &filename)
{
  llvm::SmallString<128> Path(InitialCWD);
  llvm::sys::path::append(Path, "ref-refactor", "tmp", filename);
  return std::string(Path.str());
}

void saveCallSafety()
{
  std::string Path = getFilePath("refactor_calls.txt");
  std::ofstream OS(Path.c_str());
  if (OS) {
    for (const auto &pair : ParamUnsafe) {
      OS << "UNSAFE\t" << pair.first << "\t" << pair.second << "\n";
    }
    for (const auto &pair : ParamHasSafeCall) {
      OS << "SAFE\t" << pair.first << "\t" << pair.second << "\n";
    }
  }
}

void loadCallSafety()
{
  std::ifstream file(getFilePath("refactor_calls.txt"));
  if (!file.is_open()) {
    if (Verbose) {
      llvm::errs() << "Failed to open refactor_calls.txt\n";
    }
    return;
  }
  std::string line;
  int count = 0;
  while (std::getline(file, line)) {
    if (line.empty()) {
      continue;
    }
    std::stringstream ss(line);
    std::string type, usr, idxStr;
    if (std::getline(ss, type, '\t') && std::getline(ss, usr, '\t')) {
      std::getline(ss, idxStr);
      if (!idxStr.empty()) {
        try {
          unsigned idx = std::stoul(idxStr);
          if (type == "UNSAFE") {
            ParamUnsafe.insert({usr, idx});
          } else if (type == "SAFE") {
            ParamHasSafeCall.insert({usr, idx});
          }
          count++;
        } catch (...) {}
      }
    }
  }
  if (Verbose) {
    // llvm::errs() << "Loaded " << count << " call safety entries.\n";
  }
}

void saveConstCandidate(const std::string &usr, unsigned idx)
{
  std::lock_guard<std::mutex> Lock(SaveCandidateMutex);
  std::string Path = getFilePath("refactor_const.txt");

  std::ofstream OS(Path.c_str(), std::ios::app);
  if (OS) {
    OS << usr << " " << idx << "\n";
    OS.flush();
  }
}

void loadConstCandidates()
{
  std::ifstream file(getFilePath("refactor_const.txt"));
  if (!file.is_open()) {
    return;
  }
  std::string line;
  while (std::getline(file, line)) {
    if (line.empty()) {
      continue;
    }
    std::istringstream iss(line);
    std::string usr;
    std::string idxStr;
    if (iss >> usr >> idxStr) {
      try {
        unsigned idx = std::stoul(idxStr);
        ConstCandidates.insert({usr, idx});
      } catch (...) {}
    }
  }
}

static std::string getInterfaceKey(const ValueDecl *VD)
{
  if (!VD) {
    return "";
  }
  if (const FieldDecl *FD = dyn_cast<FieldDecl>(VD)) {
    if (FD->getParent()->getIdentifier()) {
      return FD->getParent()->getNameAsString() + "::" + FD->getNameAsString();
    }
  }
  if (const ParmVarDecl *PVD = dyn_cast<ParmVarDecl>(VD)) {
    if (const FunctionDecl *FD = dyn_cast<FunctionDecl>(PVD->getDeclContext())) {
      return FD->getQualifiedNameAsString() + "::" + PVD->getNameAsString();
    }
  }
  return "";
}

bool isCandidate(const std::string &USR, unsigned ParamIndex)
{
  if (Candidates.count({USR, ParamIndex})) {
    return true;
  }

  // Fuzzy match for static functions in headers.
  // Static function USRs look like c:path@F@name#...
  size_t atPos = USR.find('@');
  if (atPos != std::string::npos && USR.substr(0, 2) == "c:") {
    std::string suffix = USR.substr(atPos);
    if (CandidateSuffixes.count(suffix)) {
      if (CandidateSuffixes[suffix].count(ParamIndex)) {
        return true;
      }
    }
  }

  return false;
}

bool isCandidateOrOverride(const FunctionDecl *FD, unsigned ParamIndex)
{
  if (!FD) {
    return false;
  }
  SmallString<128> Buf;
  if (!index::generateUSRForDecl(FD, Buf)) {
    if (isCandidate(std::string(Buf.str()), ParamIndex)) {
      return true;
    }
  }

  if (const CXXMethodDecl *MD = dyn_cast<CXXMethodDecl>(FD)) {
    for (const CXXMethodDecl *Overridden : MD->overridden_methods()) {
      if (isCandidateOrOverride(Overridden, ParamIndex)) {
        return true;
      }
    }
  }
  return false;
}

void loadCandidates()
{
  std::ifstream file(getFilePath("refactor_plan.txt"));
  if (!file.is_open()) {
    llvm::errs() << "Failed to open refactor_plan.txt\n";
    return;
  }
  std::string line;
  int count = 0;
  while (std::getline(file, line)) {
    if (line.empty()) {
      continue;
    }

    std::istringstream iss(line);
    std::string usr;
    std::string idxStr;
    std::string enabledStr;

    if (!(iss >> usr >> idxStr)) {
      llvm::errs() << "Warning: Malformed line at " << (count + 1) << ": " << line << "\n";
      continue;
    }

    // Check the 'enabled' flag if it exists.
    if (iss >> enabledStr) {
      if (enabledStr == "0") {
        continue;
      }
    }

    try {
      unsigned long idxLong = std::stoul(idxStr);
      unsigned idx = (unsigned)idxLong;
      Candidates.insert({usr, idx});

      size_t atPos = usr.find('@');
      if (atPos != std::string::npos && usr.substr(0, 2) == "c:") {
        CandidateSuffixes[usr.substr(atPos)].insert(idx);
      }

      count++;
    }
    catch (...) {
      llvm::errs() << "Warning: Failed to parse index at line " << (count + 1) << ": " << line
                   << "\n";
    }
  }

  if (Verbose) {
    llvm::errs() << "Loaded " << count << " candidates.\n";
  }
}

void loadInterfaces()
{
  std::ifstream file(getFilePath("refactor_interfaces.txt"));
  if (!file.is_open()) {
    return;
  }
  std::string line;
  while (std::getline(file, line)) {
    if (Verbose) {
      llvm::errs() << "Loading line from interfaces: " << line << "\n";
    }
    if (line.empty() || line[0] == '#') {
      continue;
    }
    std::istringstream iss(line);
    std::string member;
    iss >> member;
    if (Verbose) {
      llvm::errs() << "Loading Interface: " << member << "\n";
    }
    unsigned idx;
    while (iss >> idx) {
      InterfaceRefactors[member].push_back(idx);
    }
  }
}

void saveCandidate(const std::string &usr, unsigned idx, const std::string &name = "")
{
  if (Verbose) {
    llvm::errs() << "Saving candidate: " << usr << " " << idx << " (" << name << ")\n";
  }
  {
    std::lock_guard<std::mutex> Lock(AddressTakenMutex);
    if (FunctionsWithAddressTaken.count(usr)) {
      return;
    }
  }
  if (shouldIgnore(usr, name)) {
    if (Verbose) {
      llvm::errs() << "Ignored by pattern: " << usr << " " << name << "\n";
    }
    return;
  }
  std::lock_guard<std::mutex> Lock(SaveCandidateMutex);
  std::string Path = getFilePath("refactor_plan.txt");

  std::ofstream OS(Path.c_str(), std::ios::app);
  if (OS) {
    OS << usr << " " << idx << "\n";
    OS.flush();
  }
}

void savePointers()
{
  std::string Path = getFilePath("refactor_pointers.txt");

  std::ofstream OS(Path.c_str());
  if (OS) {
    for (const auto &usr : FunctionsWithAddressTaken) {
      OS << usr << "\n";
    }
  }
}

void loadPointers()
{
  std::ifstream file(getFilePath("refactor_pointers.txt"));
  std::string usr;
  while (file >> usr) {
    FunctionsWithAddressTaken.insert(usr);
  }
}

bool hasConflict(const Replacement &R)
{
  std::lock_guard<std::mutex> Lock(ReplacementsMutex);
  SmallString<256> NormPath(R.getFilePath());
  llvm::sys::fs::make_absolute(NormPath);
  llvm::sys::path::remove_dots(NormPath, true);
  auto &Replaces = GlobalReplacements[std::string(NormPath.str())];
  for (const auto &Existing : Replaces) {
    if (R.getOffset() < Existing.getOffset() + Existing.getLength() &&
        Existing.getOffset() < R.getOffset() + R.getLength())
    {
      return true;
    }
  }
  return false;
}

void addReplacement(const Replacement &R)
{
  std::lock_guard<std::mutex> Lock(ReplacementsMutex);

  /* Normalize file path to avoid duplicate replacements when the same header
   * is included from different compilation units with different relative paths
   * (e.g. "../device/device.h" vs "../../device/device.h"). Without this,
   * the same insertion gets added under different path keys and applied
   * multiple times, corrupting the file. */
  SmallString<256> NormPath(R.getFilePath());
  llvm::sys::fs::make_absolute(NormPath);
  llvm::sys::path::remove_dots(NormPath, true);
  std::string FilePath(NormPath.str());

  Replacement NormR(FilePath, R.getOffset(), R.getLength(), R.getReplacementText());

  auto &Replaces = GlobalReplacements[FilePath];
  /* Check for duplicates or overlapping replacements at the same offset.
   * This is important when headers are processed from multiple compilation
   * units, which can generate the same replacement multiple times. */
  for (const auto &Existing : Replaces) {
    if (Existing.getOffset() == R.getOffset()) {
      return;
    }
  }
  if (auto Err = Replaces.add(NormR)) {
    llvm::consumeError(std::move(Err));
  }
}

void dereferenceExpr(const Expr *E, SourceManager &SM, ASTContext *Context)
{
  if (!E) {
    return;
  }
  const Expr *Stripped = E->IgnoreParenImpCasts();
  SourceLocation StartLoc = SM.getSpellingLoc(Stripped->getBeginLoc());
  if (!StartLoc.isValid() || !shouldProcess(SM, StartLoc)) {
    return;
  }

  if (isa<BinaryOperator>(Stripped) || isa<AbstractConditionalOperator>(Stripped)) {
    addReplacement(Replacement(SM, StartLoc, 0, "*("));
    SourceLocation EndLoc = SM.getSpellingLoc(Stripped->getEndLoc());
    addReplacement(Replacement(
        SM, Lexer::getLocForEndOfToken(EndLoc, 0, SM, Context->getLangOpts()), 0, ")"));
  }
  else {
    addReplacement(Replacement(SM, StartLoc, 0, "*"));
  }
}

bool matchTargetType(QualType PT)
{
  if (TargetType.empty()) {
    return true;
  }

  for (const std::string &target_orig : TargetType) {
    std::string target = target_orig;
    bool targetIsConst = false;
    if (target.size() > 6 && target.substr(0, 6) == "const ") {
      targetIsConst = true;
      target = target.substr(6);
    }

    // If target specified const, but PT is not const, it's not a match
    if (targetIsConst && !PT.isConstQualified()) {
      continue;
    }

    // Now check the base type name
    QualType Unqualified = PT.getUnqualifiedType();
    std::string typeName = Unqualified.getAsString();

    auto matches = [&](const std::string &name) {
      if (name == target) {
        return true;
      }
      if (name.size() > 7 && name.substr(0, 7) == "struct " && name.substr(7) == target) {
        return true;
      }
      if (name.size() > 6 && name.substr(0, 6) == "class " && name.substr(6) == target) {
        return true;
      }
      return false;
    };

    if (matches(typeName)) {
      return true;
    }

    if (const TagType *TT = Unqualified->getAs<TagType>()) {
      if (matches(TT->getDecl()->getNameAsString())) {
        return true;
      }
      if (matches(TT->getDecl()->getQualifiedNameAsString())) {
        return true;
      }
    }
  }

  return false;
}

// --- Analysis Phase ---

bool isSafeArg(const Expr *E)
{
  if (!E) return false;
  E = E->IgnoreParenImpCasts();

  if (isa<CXXThisExpr>(E)) {
    return true;
  }
  if (isa<StringLiteral>(E)) {
    return true;
  }
  if (isa<CXXNewExpr>(E)) {
    return true;
  }
  if (const CastExpr *CE = dyn_cast<CastExpr>(E)) {
    if (CE->getCastKind() == CK_ArrayToPointerDecay) {
      return true;
    }
    return isSafeArg(CE->getSubExpr());
  }
  if (const UnaryOperator *UO = dyn_cast<UnaryOperator>(E)) {
    if (UO->getOpcode() == UO_AddrOf) {
      const Expr *Sub = UO->getSubExpr()->IgnoreParenImpCasts();
      if (isa<DeclRefExpr>(Sub)) {
        return true;
      }
      if (const MemberExpr *ME = dyn_cast<MemberExpr>(Sub)) {
        // &obj.member is safe if obj is safe
        const Expr *Base = ME->getBase()->IgnoreParenImpCasts();
        if (ME->isArrow()) {
          // &ptr->member is Unsafe (ptr could be null)
          return false;
        }
        // &obj.member
        // Recursively check base? Or assume obj is valid ref/value?
        // If we have (Expr).member, Expr is a value/reference.
        return true;
      }
      if (const ArraySubscriptExpr *ASE = dyn_cast<ArraySubscriptExpr>(Sub)) {
        // &arr[i] - Unsafe if arr is pointer or i out of bounds?
        // Let's assume unsafe to be conservative.
        return false;
      }
      // &*ptr -> Unsafe
      if (const UnaryOperator *SubUO = dyn_cast<UnaryOperator>(Sub)) {
        if (SubUO->getOpcode() == UO_Deref) {
          return false;
        }
      }
    }
  }
  if (const CallExpr *CE = dyn_cast<CallExpr>(E)) {
    // If returns reference, it's safe (address of reference)
    // But CallExpr decays to pointer?
    // If we have foo(bar()), and bar() returns T&, then arg is ImplicitCast(LValueToRValue) -> T?
    // Wait, if foo takes T*, we need T* or &T.
    // If bar() returns T*, we don't know if null.
    // If bar() returns T&, we can't pass it to T* without &.
    // So if we see &bar(), it's AddressOf(CallExpr).
    // isSafeArg handles the Expr passed to the call.
    // If the expression IS a pointer, it must be one of the safe forms.
    // If bar() returns T*, it's a CallExpr.
    // We don't know if it returns null.
    return false;
  }

  // Decay of array/function to pointer
  if (isa<DeclRefExpr>(E)) {
      QualType T = E->getType();
      if (T->isArrayType() || T->isFunctionType()) {
          return true;
      }
  }

  return false;
}

class CallScanner : public RecursiveASTVisitor<CallScanner> {
public:
  CallScanner(ASTContext *Context) : Context(Context) {}

  bool VisitFunctionDecl(FunctionDecl *FD) {
    if (FD->hasBody()) {
      TraverseStmt(FD->getBody());
    }
    return true;
  }

  bool VisitCallExpr(CallExpr *CE) {
    if (const FunctionDecl *FD = CE->getDirectCallee()) {
      handleCall(FD, CE);
    }
    return true;
  }

  bool VisitCXXConstructExpr(CXXConstructExpr *CE) {
    if (const CXXConstructorDecl *CD = CE->getConstructor()) {
      handleCall(CD, CE);
    }
    return true;
  }

  bool VisitLambdaExpr(LambdaExpr *LE) {
    return true; // We want to traverse it
  }

  bool TraverseLambdaExpr(LambdaExpr *LE) {
    return RecursiveASTVisitor<CallScanner>::TraverseLambdaExpr(LE);
  }

private:
  ASTContext *Context;

  template <typename ExprT>
  void handleCall(const FunctionDecl *FD, ExprT *CE) {
    if (!FD) return;
    FD = FD->getCanonicalDecl();
    SmallString<128> Buf;
    if (index::generateUSRForDecl(FD, Buf)) {
      return;
    }
    std::string USR = std::string(Buf.str());

    for (unsigned i = 0; i < CE->getNumArgs(); ++i) {
      if (i >= FD->getNumParams()) break;
      const ParmVarDecl *PVD = FD->getParamDecl(i);
      
      if (!PVD->getType()->isPointerType()) continue;

      const Expr *Arg = CE->getArg(i);
      bool Safe = isSafeArg(Arg);

      std::lock_guard<std::mutex> Lock(CallAnalysisMutex);
      if (Safe) {
        ParamHasSafeCall.insert({USR, i});
      } else {
        ParamUnsafe.insert({USR, i});
      }
    }
  }
};

bool IsRefactorable(const ValueDecl *VD)
{
  QualType T = VD->getType();
  if (!T->isPointerType()) {
    return false;
  }

  QualType PT = T->getPointeeType();
  if (PT->isVoidType()) {
    return false;
  }

  // Check for default arguments that are nullptr
  if (const ParmVarDecl *PVD = dyn_cast<ParmVarDecl>(VD)) {
    if (PVD->hasDefaultArg()) {
      const Expr *Default = PVD->getDefaultArg();
      if (Default) {
        Default = Default->IgnoreParenImpCasts();
        if (isa<CXXNullPtrLiteralExpr>(Default) || isa<GNUNullExpr>(Default)) {
          return false;
        }
        if (const IntegerLiteral *IL = dyn_cast<IntegerLiteral>(Default)) {
          if (IL->getValue() == 0) {
            return false;
          }
        }
      }
    }
  }

  // Check if we can actually refactor it (find the star)
  if (const DeclaratorDecl *DD = dyn_cast<DeclaratorDecl>(VD)) {
    if (TypeSourceInfo *TSI = DD->getTypeSourceInfo()) {
      TypeLoc TL = TSI->getTypeLoc();
      while (auto QTL = TL.getAs<QualifiedTypeLoc>()) {
        TL = QTL.getUnqualifiedLoc();
      }
      if (TL.getAs<PointerTypeLoc>().isNull()) {
        return false;
      }
    }
  }

  if (!matchTargetType(PT)) {
    return false;
  }

  return true;
}

bool IsRefactorableReturn(const FunctionDecl *FD)
{
  QualType T = FD->getReturnType();
  if (!T->isPointerType()) {
    return false;
  }

  QualType PT = T->getPointeeType();
  if (PT->isVoidType()) {
    return false;
  }

  if (!matchTargetType(PT)) {
    return false;
  }

  return true;
}

class FunctionPointerDetector : public RecursiveASTVisitor<FunctionPointerDetector> {
 public:
  FunctionPointerDetector(ASTContext *Context) : Context(Context) {}

  bool VisitTypedefNameDecl(TypedefNameDecl *TND)
  {
    std::string Key = TND->getNameAsString();
    if (InterfaceRefactors.count(Key)) {
      SmallString<128> Buf;
      if (!index::generateUSRForDecl(TND, Buf)) {
        for (unsigned idx : InterfaceRefactors[Key]) {
          saveCandidate(std::string(Buf.str()), idx, Key);
        }
      }
    }
    return true;
  }

  bool TraverseUnaryExprOrTypeTraitExpr(UnaryExprOrTypeTraitExpr * /*S*/)
  {
    return true;
  }

  bool VisitDeclRefExpr(DeclRefExpr *DRE)
  {
    const FunctionDecl *FD = dyn_cast<FunctionDecl>(DRE->getDecl());
    
    // Handle auto variables initialized with lambdas
    if (!FD) {
        if (const VarDecl *VD = dyn_cast<VarDecl>(DRE->getDecl())) {
            if (VD->hasInit()) {
                 const Expr *Init = VD->getInit()->IgnoreParenImpCasts();
                 // Handle MaterializeTemporaryExpr etc if needed, though IgnoreParenImpCasts is usually enough for simple inits
                 if (const MaterializeTemporaryExpr *MTE = dyn_cast<MaterializeTemporaryExpr>(Init)) {
                     Init = MTE->getSubExpr()->IgnoreParenImpCasts();
                 }
                 
                 if (const LambdaExpr *LE = dyn_cast<LambdaExpr>(Init)) {
                     FD = LE->getCallOperator();
                 }
            }
        }
    }

    if (FD) {
        const ValueDecl *TargetDecl = determineTarget(DRE);
        bool isInterfaceAssignment = false;
        
        if (TargetDecl) {
            checkAndSaveCandidate(FD, TargetDecl, isInterfaceAssignment);
        }

        if (!isInterfaceAssignment) {
            // Check if it is a direct call (we don't mark callee as address taken)
            if (!isCallExpr(DRE)) {
                 SmallString<128> Buf;
                  if (!index::generateUSRForDecl(FD, Buf)) {
                    std::lock_guard<std::mutex> Lock(AddressTakenMutex);
                    FunctionsWithAddressTaken.insert(std::string(Buf.str()));
                  }
            }
        }
    }
    return true;
  }

  bool VisitLambdaExpr(LambdaExpr *LE) {
      if (const CXXMethodDecl *MD = LE->getCallOperator()) {
          const ValueDecl *TargetDecl = determineTarget(LE);
          bool isInterfaceAssignment = false;
          if (TargetDecl) {
              checkAndSaveCandidate(MD, TargetDecl, isInterfaceAssignment);
          }
      }
      return true;
  }

 private:
  ASTContext *Context;

  bool isCallExpr(const Expr *E) {
      auto Parents = Context->getParents(*E);
      const Stmt *Parent = nullptr;
      while (!Parents.empty()) {
        const Stmt *P = Parents[0].get<Stmt>();
        if (P && (isa<ParenExpr>(P) || isa<ImplicitCastExpr>(P) || isa<CStyleCastExpr>(P))) {
          Parents = Context->getParents(*P);
          continue;
        }
        Parent = P;
        break;
      }
      if (Parent) {
        if (const CallExpr *CE = dyn_cast<CallExpr>(Parent)) {
          if (CE->getCallee()->IgnoreParenImpCasts() == E) {
            return true;
          }
        }
      }
      return false;
  }

  const ValueDecl* determineTarget(const Expr *Child) {
      const Stmt *Current = Child;
      auto Parents = Context->getParents(*Child);
      
      while (!Parents.empty()) {
        const Stmt *P = Parents[0].get<Stmt>();
        // If P is null, it might be a Decl (handled after loop)
        if (!P) break;
        
        // Skip wrapper expressions to find the ultimate usage
        if (isa<ParenExpr>(P) || isa<ImplicitCastExpr>(P) || isa<CStyleCastExpr>(P) || 
            isa<MaterializeTemporaryExpr>(P) || isa<CXXBindTemporaryExpr>(P) ||
            isa<MemberExpr>(P) || isa<CXXMemberCallExpr>(P)) 
        {
          Current = P;
          Parents = Context->getParents(*P);
          continue;
        }
        
        // 1. Assignment: target = Child
        if (const BinaryOperator *BO = dyn_cast<BinaryOperator>(P)) {
           if (BO->getOpcode() == BO_Assign) {
              if (BO->getRHS() == Current) {
                  Expr *LHS = BO->getLHS()->IgnoreParenImpCasts();
                  if (const MemberExpr *ME = dyn_cast<MemberExpr>(LHS)) {
                    return ME->getMemberDecl();
                  }
                  else if (const DeclRefExpr *DRE_LHS = dyn_cast<DeclRefExpr>(LHS)) {
                    return DRE_LHS->getDecl();
                  }
              }
           }
        }
        // 2. Call argument: func(..., Child, ...)
        else if (const CallExpr *CE = dyn_cast<CallExpr>(P)) {
            for (unsigned i = 0; i < CE->getNumArgs(); ++i) {
                if (CE->getArg(i) == Current) {
                    if (const FunctionDecl *Callee = CE->getDirectCallee()) {
                        if (i < Callee->getNumParams()) {
                            return Callee->getParamDecl(i);
                        }
                    }
                    break;
                }
            }
        }
        // 3. Init list: {..., Child, ...}
        else if (const InitListExpr *ILE = dyn_cast<InitListExpr>(P)) {
            // Check both syntactic and semantic forms just in case
            const InitListExpr *Forms[] = {ILE, ILE->getSemanticForm(), ILE->getSyntacticForm()};
            for (const InitListExpr *Form : Forms) {
                if (!Form) continue;
                for (unsigned i = 0; i < Form->getNumInits(); ++i) {
                    if (Form->getInit(i) == Current) {
                         if (const CXXRecordDecl *RD = Form->getType()->getAsCXXRecordDecl()) {
                            auto it = RD->field_begin();
                            for (unsigned j = 0; j < i && it != RD->field_end(); ++j, ++it) {
                              ;
                            }
                            if (it != RD->field_end()) {
                              return *it;
                            }
                         }
                         goto found_init;
                    }
                }
            }
            found_init:;
        }
        
        break;
      }

      if (!Parents.empty()) {
        if (const Decl *D = Parents[0].get<Decl>()) {
          if (const VarDecl *VD = dyn_cast<VarDecl>(D)) {
             if (VD->getInit() == Current) {
                return VD;
             }
          }
        }
      }
      
      return nullptr;
  }

  void checkAndSaveCandidate(const FunctionDecl *FD, const ValueDecl *TargetDecl, bool &isInterfaceAssignment) {
      std::string Key = getInterfaceKey(TargetDecl);
      if (!Key.empty() && InterfaceRefactors.count(Key)) {
        isInterfaceAssignment = true;
        SmallString<128> Buf;
        if (!index::generateUSRForDecl(FD, Buf)) {
          for (unsigned idx : InterfaceRefactors[Key]) {
            saveCandidate(std::string(Buf.str()), idx, FD->getNameAsString());
          }
          // Also refactor the interface declaration itself (variable/member)
          SmallString<128> TargetBuf;
          if (!index::generateUSRForDecl(TargetDecl, TargetBuf)) {
            for (unsigned idx : InterfaceRefactors[Key]) {
              saveCandidate(std::string(TargetBuf.str()), idx, TargetDecl->getNameAsString());
            }
          }
        }
      }

      // Also check by Type name (for using/typedef)
      QualType QT = TargetDecl->getType();
      const Type *T = QT.getTypePtr();
      while (T) {
        if (const TypedefType *TT = T->getAs<TypedefType>()) {
          std::string TDName = TT->getDecl()->getNameAsString();
          if (InterfaceRefactors.count(TDName)) {
            isInterfaceAssignment = true;
            SmallString<128> Buf;
            if (!index::generateUSRForDecl(FD, Buf)) {
              for (unsigned idx : InterfaceRefactors[TDName]) {
                saveCandidate(std::string(Buf.str()), idx, FD->getNameAsString());
              }
            }
          }
        }
        if (T->isPointerType()) {
          T = T->getPointeeType().getTypePtr();
        }
        else {
          break;
        }
      }
  }
};

class SafetyChecker : public RecursiveASTVisitor<SafetyChecker> {
 public:
  SafetyChecker(const ValueDecl *Target, ASTContext *Ctx) : Target(Target), Context(Ctx) {}

  bool IsSafe = true;
  bool HasDirectUse = false;
  bool HasNullCheck = false;

  bool VisitDeclRefExpr(DeclRefExpr *DRE)
  {
    if (!IsSafe) {
      return false;
    }
    if (DRE->getDecl() != Target) {
      return true;
    }

    auto Parents = Context->getParents(*DRE);
    const Stmt *Parent = nullptr;
    const Stmt *Child = DRE;

    while (!Parents.empty()) {
      const Stmt *P = Parents[0].get<Stmt>();
      if (P && (isa<ParenExpr>(P) || isa<CastExpr>(P))) {
        Child = P;
        Parents = Context->getParents(*P);
        continue;
      }
      Parent = P;
      break;
    }

    if (!Parent) {
      if (const Decl *D = Parents[0].get<Decl>()) {
        if (isa<VarDecl>(D)) {
          // Only allow assignment to another variable if we are refactoring a parameter.
          // For local variables, assignment to another pointer often implies aliasing/null-checks
          // which we don't track well enough.
          if (isa<ParmVarDecl>(Target)) {
            if (Verbose) {
              llvm::errs() << "    Safe: ParmVarDecl used in initialization of VarDecl\n";
            }
            return true;
          }
        }
      }

      if (Verbose) {
        SourceManager &SM = Context->getSourceManager();
        if (const Decl *D2 = Parents[0].get<Decl>()) {
          llvm::errs() << "    Unsafe: Unknown parent Decl kind=" << D2->getDeclKindName()
                       << " for " << Target->getNameAsString()
                       << " at " << DRE->getBeginLoc().printToString(SM) << "\n";
        }
        else {
          llvm::errs() << "    Unsafe: Unknown parent (not Stmt, not Decl) at "
                       << DRE->getBeginLoc().printToString(SM) << "\n";
        }
      }
      IsSafe = false;
      return false;
    }

    if (const UnaryOperator *UO = dyn_cast<UnaryOperator>(Parent)) {
      if (UO->getOpcode() == UO_AddrOf) {
        if (Verbose) {
          llvm::errs() << "    Unsafe: Address taken\n";
        }
        IsSafe = false;
        return false;
      }
      if (UO->isIncrementDecrementOp()) {
        if (Verbose) {
          llvm::errs() << "    Unsafe: Inc/Dec\n";
        }
        IsSafe = false;
        return false;
      }
      if (UO->getOpcode() == UO_LNot) {
        if (isa<ParmVarDecl>(Target)) {
          HasNullCheck = true;
        }
        else {
          if (Verbose) {
            llvm::errs() << "    Unsafe: Logical Not (Null check)\n";
          }
          IsSafe = false;
          return false;
        }
      }
    }

    if (const BinaryOperator *BO = dyn_cast<BinaryOperator>(Parent)) {
      if (BO->isAssignmentOp() && BO->getLHS()->IgnoreParenImpCasts() == DRE) {
        if (Verbose) {
          llvm::errs() << "    Unsafe: Assigned to\n";
        }
        IsSafe = false;
        return false;
      }
      if (BO->isAdditiveOp()) {
        if (Verbose) {
          llvm::errs() << "    Unsafe: Pointer arithmetic\n";
        }
        IsSafe = false;
        return false;
      }
      if (BO->isLogicalOp() || BO->isComparisonOp()) {
        if (isa<ParmVarDecl>(Target)) {
          HasNullCheck = true;
        }
        else {
          if (Verbose) {
            llvm::errs() << "    Unsafe: Logical/Comparison (Null check)\n";
          }
          IsSafe = false;
          return false;
        }
      }
    }

    if (/*const ArraySubscriptExpr *ASE =*/dyn_cast<ArraySubscriptExpr>(Parent)) {
      if (Verbose) {
        llvm::errs() << "    Unsafe: Array subscript\n";
      }
      IsSafe = false;
      return false;
    }

    if (isa<IfStmt>(Parent) || isa<WhileStmt>(Parent) ||
        isa<DoStmt>(Parent) || isa<ForStmt>(Parent))
    {
      if (isa<ParmVarDecl>(Target)) {
        HasNullCheck = true;
      }
      else {
        if (Verbose) {
          llvm::errs() << "    Unsafe: Control flow condition (Null check)\n";
        }
        IsSafe = false;
        return false;
      }
    }

    if (const ConditionalOperator *CO = dyn_cast<ConditionalOperator>(Parent)) {
      if (CO->getCond() == Child) {
        if (isa<ParmVarDecl>(Target)) {
          HasNullCheck = true;
        }
        else {
          if (Verbose) {
            llvm::errs() << "    Unsafe: Conditional operator condition\n";
          }
          IsSafe = false;
          return false;
        }
      }
    }

    if (isa<UnaryExprOrTypeTraitExpr>(Parent)) {
      if (Verbose) {
        llvm::errs() << "    Unsafe: sizeof/alignof/type trait\n";
      }
      IsSafe = false;
      return false;
    }

    if (isa<CXXDeleteExpr>(Parent)) {
      if (Verbose) {
        llvm::errs() << "    Unsafe: delete expression\n";
      }
      IsSafe = false;
      return false;
    }

    /* Track whether the pointer has any direct use (dereference, member
     * access) vs. only being passed through to other function calls or
     * returned. Only dereference and arrow member access count, since
     * those are the operations that become natural with references.
     * Exclude sizeof/alignof expressions — they don't dereference at
     * runtime. */
    if (const MemberExpr *ME = dyn_cast<MemberExpr>(Parent)) {
      if (ME->isArrow()) {
        /* Check that this isn't inside a sizeof/alignof by walking
         * up through casts and parens to find the real grandparent. */
        bool insideSizeof = false;
        auto Ancestors = Context->getParents(*ME);
        while (!Ancestors.empty()) {
          if (const Stmt *A = Ancestors[0].get<Stmt>()) {
            if (isa<UnaryExprOrTypeTraitExpr>(A)) {
              insideSizeof = true;
              break;
            }
            if (isa<ParenExpr>(A) || isa<CastExpr>(A)) {
              Ancestors = Context->getParents(*A);
              continue;
            }
          }
          break;
        }
        if (!insideSizeof) {
          HasDirectUse = true;
        }
      }
    }
    if (const UnaryOperator *UO = dyn_cast<UnaryOperator>(Parent)) {
      if (UO->getOpcode() == UO_Deref) {
        HasDirectUse = true;
      }
    }

    return true;
  }

 private:
  const ValueDecl *Target;
  ASTContext *Context;
};

class ReturnChecker : public RecursiveASTVisitor<ReturnChecker> {
 public:
  ReturnChecker() = default;

  bool IsSafe = true;
  bool HasReturn = false;

  bool VisitReturnStmt(ReturnStmt *RS)
  {
    HasReturn = true;
    const Expr *E = RS->getRetValue();
    if (!E) {
      IsSafe = false;
      return false;
    }

    E = E->IgnoreParenImpCasts();

    if (const UnaryOperator *UO = dyn_cast<UnaryOperator>(E)) {
      if (UO->getOpcode() == UO_AddrOf) {
        return true;
      }
    }

    if (isa<StringLiteral>(E)) {
      return true;
    }

    if (Verbose) {
      llvm::errs() << "    Unsafe Return: Not a simple address-of\n";
    }
    IsSafe = false;
    return false;
  }
};

class AssignmentChecker : public RecursiveASTVisitor<AssignmentChecker> {
 public:
  AssignmentChecker(const VarDecl *Target) : Target(Target) {}

  bool IsReassigned = false;

  bool VisitBinaryOperator(BinaryOperator *BO)
  {
    if (BO->isAssignmentOp()) {
      Expr *LHS = BO->getLHS()->IgnoreParenImpCasts();
      if (const DeclRefExpr *DRE = dyn_cast<DeclRefExpr>(LHS)) {
        if (DRE->getDecl() == Target) {
          if (Verbose) {
            llvm::errs() << "    Unsafe: Reassigned\n";
          }
          IsReassigned = true;
          return false;
        }
      }
    }
    return true;
  }

 private:
  const VarDecl *Target;
};

static bool requiresNonConst(QualType T)
{
  if (T->isReferenceType() || T->isPointerType()) {
    QualType PT = T->getPointeeType();
    if (PT->isVoidType()) {
      return !PT.isConstQualified();
    }
    // For reference/pointer to a pointer type (e.g. Mesh* const&),
    // adding const to the inner pointee would change T* to const T*,
    // which is a different type and can't bind to the reference.
    if (PT->isPointerType() && !PT->getPointeeType().isConstQualified()) {
      return true;
    }
    return !PT.isConstQualified();
  }
  if (const ArrayType *AT = T->getAsArrayTypeUnsafe()) {
    return !AT->getElementType().isConstQualified();
  }
  // Dependent types (template parameters, unresolved types) can't be
  // verified, so treat as potentially non-const.
  if (T->isDependentType()) {
    return !T.isConstQualified();
  }
  return false;
}

static std::mutex ConstUnsafeMutex;
static std::set<std::pair<std::string, unsigned>> ConstUnsafeParams;

void saveConstUnsafe()
{
  std::string Path = getFilePath("refactor_const_unsafe.txt");
  std::ofstream OS(Path.c_str());
  if (OS) {
    for (const auto &pair : ConstUnsafeParams) {
      OS << pair.first << "\t" << pair.second << "\n";
    }
  }
}

void loadConstUnsafe()
{
  std::ifstream file(getFilePath("refactor_const_unsafe.txt"));
  if (!file.is_open()) {
    return;
  }
  std::string line;
  while (std::getline(file, line)) {
    if (line.empty()) {
      continue;
    }
    std::stringstream ss(line);
    std::string usr, idxStr;
    if (std::getline(ss, usr, '\t') && std::getline(ss, idxStr)) {
      try {
        unsigned idx = std::stoul(idxStr);
        ConstUnsafeParams.insert({usr, idx});
      } catch (...) {}
    }
  }
}

class ConstChecker : public RecursiveASTVisitor<ConstChecker> {
 public:
  ConstChecker(const ValueDecl *Target, const FunctionDecl *FD, ASTContext *Ctx)
      : Target(Target), FD(FD), Context(Ctx)
  {
  }

  bool IsConstSafe = true;

  bool checkMutation(const Expr *E, bool CheckPointee)
  {
    auto Parents = Context->getParents(*E);
    if (Parents.empty()) {
      return true;
    }

    if (Verbose) {
      llvm::errs() << "  checkMutation: E=" << E->getStmtClassName()
                   << " CheckPointee=" << CheckPointee << "\n";
    }

    for (const auto &ParentNode : Parents) {
      if (Verbose) {
        llvm::errs() << "    ParentNode kind: " << ParentNode.getNodeKind().asStringRef() << "\n";
      }
      const Stmt *P = ParentNode.get<Stmt>();
      const Decl *PD = ParentNode.get<Decl>();
      const CXXCtorInitializer *CI = ParentNode.get<CXXCtorInitializer>();

      if (Verbose) {
        if (P) llvm::errs() << "    Parent Stmt: " << P->getStmtClassName() << "\n";
        if (PD) llvm::errs() << "    Parent Decl: " << PD->getDeclKindName() << "\n";
        if (CI) llvm::errs() << "    Parent CI\n";
      }

      if (PD) {
        if (const VarDecl *VD = dyn_cast<VarDecl>(PD)) {
          if (requiresNonConst(VD->getType())) {
            if (Verbose) {
              llvm::errs() << "    Unsafe Const: Assigned to non-const VarDecl "
                           << VD->getNameAsString() << "\n";
            }
            IsConstSafe = false;
            return false;
          }
        }
        if (const CXXConstructorDecl *CD = dyn_cast<CXXConstructorDecl>(PD)) {
          for (const auto *Init : CD->inits()) {
            if (Init->getInit() && Init->getInit()->IgnoreParenImpCasts() == E->IgnoreParenImpCasts()) {
              if (FieldDecl *Member = Init->getAnyMember()) {
                if (requiresNonConst(Member->getType())) {
                  if (Verbose) {
                    llvm::errs() << "    Unsafe Const: Initializer for non-const field "
                                 << Member->getNameAsString() << "\n";
                  }
                  IsConstSafe = false;
                  return false;
                }
              }
              // Base class initializers in uninstantiated templates use
              // ParenListExpr instead of CXXConstructExpr, so we can't
              // verify parameter constness. Be conservative.
              if (Init->isBaseInitializer()) {
                if (Verbose) {
                  llvm::errs() << "    Unsafe Const: Used in base class initializer\n";
                }
                IsConstSafe = false;
                return false;
              }
            }
          }
        }
      }

      if (CI) {
        if (FieldDecl *Member = CI->getAnyMember()) {
          if (requiresNonConst(Member->getType())) {
            if (Verbose) {
              llvm::errs() << "    Unsafe Const: Initializer for non-const member "
                           << Member->getNameAsString() << "\n";
            }
            IsConstSafe = false;
            return false;
          }
        }
      }

      if (P) {
        // Skip wrappers
        if (isa<ParenExpr>(P) || isa<ParenListExpr>(P) ||
            isa<FullExpr>(P) ||
            isa<MaterializeTemporaryExpr>(P) || isa<CXXBindTemporaryExpr>(P))
        {
          if (!checkMutation(cast<Expr>(P), CheckPointee)) {
            return false;
          }
          continue;
        }

        // ImplicitCastExpr: mostly a wrapper, but check for casts to
        // non-const void* which would fail if the source becomes const.
        if (const ImplicitCastExpr *ICE = dyn_cast<ImplicitCastExpr>(P)) {
          QualType DestType = ICE->getType();
          if (DestType->isPointerType() && DestType->getPointeeType()->isVoidType() &&
              !DestType->getPointeeType().isConstQualified()) {
            if (Verbose) {
              llvm::errs() << "    Unsafe Const: Implicit cast to non-const void*\n";
            }
            IsConstSafe = false;
            return false;
          }
          if (!checkMutation(cast<Expr>(P), CheckPointee)) {
            return false;
          }
          continue;
        }

        if (const CastExpr *CE = dyn_cast<CastExpr>(P)) {
          if (!isa<CXXConstCastExpr>(CE) && requiresNonConst(CE->getType())) {
            if (Verbose) {
              llvm::errs() << "    Unsafe Const: Cast to non-const type "
                           << CE->getType().getAsString() << "\n";
            }
            IsConstSafe = false;
            return false;
          }
          if (!checkMutation(CE, CheckPointee)) {
            return false;
          }
          continue;
        }

        if (const BinaryOperator *BO = dyn_cast<BinaryOperator>(P)) {
          if (BO->isAssignmentOp()) {
            if (BO->getLHS()->IgnoreParenImpCasts() == E->IgnoreParenImpCasts()) {
              if (CheckPointee) {
                if (Verbose) {
                  llvm::errs() << "    Unsafe Const: Assignment to pointee\n";
                }
                IsConstSafe = false;
                return false;
              }
              if (!checkMutation(BO, CheckPointee)) {
                return false;
              }
            }
            else if (BO->getRHS()->IgnoreParenImpCasts() == E->IgnoreParenImpCasts()) {
              if (requiresNonConst(BO->getLHS()->getType())) {
                if (Verbose) {
                  llvm::errs() << "    Unsafe Const: Assigned to non-const LValue\n";
                }
                IsConstSafe = false;
                return false;
              }
            }
          }
          else if (BO->isAdditiveOp() || BO->isComparisonOp()) {
            if (!checkMutation(BO, CheckPointee)) {
              return false;
            }
          }
        }

        if (const UnaryOperator *UO = dyn_cast<UnaryOperator>(P)) {
          if (UO->getOpcode() == UO_AddrOf) {
            if (!CheckPointee) {
              if (Verbose) {
                llvm::errs() << "    Unsafe Const: Address taken\n";
              }
              IsConstSafe = false;
              return false;
            }
            // Address of pointee: check if resulting pointer is used to mutate
            if (!checkMutation(UO, false)) {
              return false;
            }
          }
          else if (UO->getOpcode() == UO_Deref) {
            if (!checkMutation(UO, true)) {
              return false;
            }
          }
          else if (UO->isIncrementDecrementOp()) {
            if (UO->getSubExpr()->IgnoreParenImpCasts() == E->IgnoreParenImpCasts()) {
              if (CheckPointee) {
                if (Verbose) {
                  llvm::errs() << "    Unsafe Const: Inc/Dec of pointee\n";
                }
                IsConstSafe = false;
                return false;
              }
              if (!checkMutation(UO, CheckPointee)) {
                return false;
              }
            }
          }
        }

        if (const ConditionalOperator *CO = dyn_cast<ConditionalOperator>(P)) {
          if (!checkMutation(CO, CheckPointee)) {
            return false;
          }
        }

        if (const InitListExpr *ILE = dyn_cast<InitListExpr>(P)) {
          if (const RecordDecl *RD = ILE->getType()->getAsRecordDecl()) {
            unsigned InitIdx = 0;
            for (; InitIdx < ILE->getNumInits(); ++InitIdx) {
              if (ILE->getInit(InitIdx)->IgnoreParenImpCasts() == E->IgnoreParenImpCasts()) {
                break;
              }
            }
            if (InitIdx < ILE->getNumInits()) {
              auto it = RD->field_begin();
              for (unsigned j = 0; j < InitIdx && it != RD->field_end(); ++j, ++it) {
                ;
              }
              if (it != RD->field_end()) {
                if (requiresNonConst(it->getType())) {
                  if (Verbose) {
                    llvm::errs() << "    Unsafe Const: Initializer for non-const field "
                                 << it->getNameAsString() << "\n";
                  }
                  IsConstSafe = false;
                  return false;
                }
              }
            }
          }
          if (!checkMutation(ILE, CheckPointee)) {
            return false;
          }
        }

        if (const CXXNewExpr *NE = dyn_cast<CXXNewExpr>(P)) {
          for (unsigned i = 0; i < NE->getNumPlacementArgs(); ++i) {
            if (NE->getPlacementArg(i)->IgnoreParenImpCasts() == E->IgnoreParenImpCasts()) {
              if (Verbose) {
                llvm::errs() << "    Unsafe Const: Used in placement new\n";
              }
              IsConstSafe = false;
              return false;
            }
          }
        }

        if (const CallExpr *CE = dyn_cast<CallExpr>(P)) {
          if (const CXXMemberCallExpr *MCE = dyn_cast<CXXMemberCallExpr>(CE)) {
            if (MCE->getImplicitObjectArgument()->IgnoreParenImpCasts() == E->IgnoreParenImpCasts() ||
                (MCE->getCallee() && MCE->getCallee()->IgnoreParenImpCasts() == E->IgnoreParenImpCasts()))
            {
              const CXXMethodDecl *MD = MCE->getMethodDecl();
              if (!MD || !MD->isConst()) {
                if (Verbose) {
                  llvm::errs() << "    Unsafe Const: Non-const (or unresolved) method call\n";
                }
                IsConstSafe = false;
                return false;
              }
            }
          }

          // CXXOperatorCallExpr for member operators (e.g. operator=) has the
          // object as getArg(0) but it's not in the parameter list. Check if
          // our expression is the implicit object of a non-const operator.
          if (const CXXOperatorCallExpr *OCE = dyn_cast<CXXOperatorCallExpr>(CE)) {
            if (const CXXMethodDecl *MD = dyn_cast_or_null<CXXMethodDecl>(OCE->getDirectCallee())) {
              if (OCE->getNumArgs() > 0 &&
                  OCE->getArg(0)->IgnoreParenImpCasts() == E->IgnoreParenImpCasts()) {
                if (!MD->isConst()) {
                  if (Verbose) {
                    llvm::errs() << "    Unsafe Const: Non-const operator call on object\n";
                  }
                  IsConstSafe = false;
                  return false;
                }
              }
            }
          }

          const FunctionDecl *CalleeFD = CE->getDirectCallee();
          // For CXXOperatorCallExpr with member operators, arg[0] is the
          // implicit object and doesn't correspond to a parameter.
          unsigned argOffset = 0;
          if (const auto *OCE = dyn_cast<CXXOperatorCallExpr>(CE)) {
            if (const auto *MD = dyn_cast_or_null<CXXMethodDecl>(OCE->getDirectCallee())) {
              if (!MD->isStatic()) {
                argOffset = 1;
              }
            }
          }
          for (unsigned i = 0; i < CE->getNumArgs(); ++i) {
            if (CE->getArg(i)->IgnoreParenImpCasts() == E->IgnoreParenImpCasts()) {
              if (!CalleeFD) {
                IsConstSafe = false;
                return false;
              }
              unsigned paramIdx = i - argOffset;
              if (paramIdx >= CalleeFD->getNumParams()) {
                IsConstSafe = false;
                return false;
              }
              const ParmVarDecl *PVD = CalleeFD->getParamDecl(paramIdx);
              // Dependent types (e.g. template parameter packs) can't be
              // verified, so be conservative and treat as non-const.
              if (PVD->getType()->isDependentType() || requiresNonConst(PVD->getType())) {
                if (Verbose) {
                  llvm::errs() << "    Unsafe Const: Passed as non-const ref/ptr to "
                               << CalleeFD->getNameAsString() << "\n";
                }
                IsConstSafe = false;
                return false;
              }
            }
          }
          // If the target is the return value of a call, we should check its usage
          if (!checkMutation(CE, CheckPointee)) {
            return false;
          }
        }

        if (const CXXConstructExpr *CE = dyn_cast<CXXConstructExpr>(P)) {
          for (unsigned i = 0; i < CE->getNumArgs(); ++i) {
            if (CE->getArg(i)->IgnoreParenImpCasts() == E->IgnoreParenImpCasts()) {
              const CXXConstructorDecl *CD = CE->getConstructor();
              if (!CD) {
                IsConstSafe = false;
                return false;
              }
              if (i >= CD->getNumParams()) {
                IsConstSafe = false;
                return false;
              }
              const ParmVarDecl *PVD = CD->getParamDecl(i);
              if (requiresNonConst(PVD->getType())) {
                if (Verbose) {
                  llvm::errs() << "    Unsafe Const: Passed to non-const constructor param\n";
                }
                IsConstSafe = false;
                return false;
              }
            }
          }
          if (!checkMutation(CE, CheckPointee)) {
            return false;
          }
        }

        if (const ArraySubscriptExpr *ASE = dyn_cast<ArraySubscriptExpr>(P)) {
          if (ASE->getBase()->IgnoreParenImpCasts() == E->IgnoreParenImpCasts()) {
            if (!checkMutation(ASE, true)) {
              return false;
            }
          }
        }

        if (const MemberExpr *ME = dyn_cast<MemberExpr>(P)) {
          if (ME->getBase()->IgnoreParenImpCasts() == E->IgnoreParenImpCasts()) {
            if (!checkMutation(ME, ME->isArrow() ? true : CheckPointee)) {
              return false;
            }
          }
        }

        // Dependent member expressions (in templates) can't be resolved,
        // so we can't verify if the member method is const. Be conservative.
        if (isa<CXXDependentScopeMemberExpr>(P)) {
          if (CheckPointee) {
            if (Verbose) {
              llvm::errs() << "    Unsafe Const: Dependent scope member expression\n";
            }
            IsConstSafe = false;
            return false;
          }
          if (!checkMutation(cast<Expr>(P), true)) {
            return false;
          }
        }

        if (const ReturnStmt *RS = dyn_cast<ReturnStmt>(P)) {
          if (requiresNonConst(FD->getReturnType())) {
            if (Verbose) {
              llvm::errs() << "    Unsafe Const: Returned as non-const\n";
            }
            IsConstSafe = false;
            return false;
          }
        }
      }
    }

    return true;
  }

  bool VisitDeclRefExpr(DeclRefExpr *DRE)
  {
    if (!IsConstSafe) {
      return false;
    }
    if (DRE->getDecl() != Target) {
      return true;
    }

    if (Verbose) {
      llvm::errs() << "VisitDeclRefExpr: " << DRE->getDecl()->getNameAsString() << "\n";
    }

    return checkMutation(DRE, Target->getType()->isReferenceType());
  }

 private:
  const ValueDecl *Target;
  const FunctionDecl *FD;
  ASTContext *Context;
};

class AnalysisCallback : public MatchFinder::MatchCallback {
 public:
  void run(const MatchFinder::MatchResult &Result) override
  {
    const FunctionDecl *FD = Result.Nodes.getNodeAs<FunctionDecl>("func");
    if (!FD) {
      return;
    }

    if (Verbose) {
      llvm::errs() << "MATCHED Function: " << FD->getNameAsString() << " at "
                   << FD->getLocation().printToString(Result.Context->getSourceManager()) << "\n";
    }

    if (FD->isMain()) {
      return;
    }

    ASTContext *Context = Result.Context;
    SourceManager &SM = Context->getSourceManager();

    SourceLocation Loc = FD->getLocation();
    if (!shouldProcess(SM, SM.getExpansionLoc(Loc))) {
      return;
    }

    if (Verbose) {
      llvm::errs() << "Analyzing function: " << FD->getNameAsString() << "\n";
    }

    // Check for explicit configuration (Interfaces or Regular Functions)
    std::string QualName = FD->getQualifiedNameAsString();
    if (Verbose) {
      llvm::errs() << "Checking QualName: " << QualName
                   << " against InterfaceRefactors (size=" << InterfaceRefactors.size() << ")\n";
      for (auto const &[key, val] : InterfaceRefactors) {
        if (key == QualName) {
          llvm::errs() << "  FOUND MATCH in InterfaceRefactors for " << key << "\n";
        }
      }
    }
    if (InterfaceRefactors.count(QualName)) {
      SmallString<128> BufUSR;
      if (!index::generateUSRForDecl(FD, BufUSR)) {
        std::string usr = std::string(BufUSR.str());
        if (Verbose) {
          llvm::errs() << "  Generated USR: " << usr << "\n";
        }
        for (unsigned idx : InterfaceRefactors[QualName]) {
          if (Verbose) {
            llvm::errs() << "    Candidate for refactor: " << QualName << " param " << idx << "\n";
          }
          if (idx < FD->getNumParams()) {
            QualType T = FD->getParamDecl(idx)->getType();
            if (T->isPointerType() || T->isReferenceType()) {
              if (Verbose) {
                llvm::errs() << "      Param " << idx
                             << " IS pointer or reference type, saving...\n";
              }
              saveCandidate(usr, idx, FD->getNameAsString());
            }
            else {
              if (Verbose) {
                llvm::errs() << "      Param " << idx << " is NOT pointer or reference type ("
                             << T.getAsString() << ")\n";
              }
            }
          }
          else if (idx == ReturnIndex) {
            QualType T = FD->getReturnType();
            if (T->isPointerType() || T->isReferenceType()) {
              if (Verbose) {
                llvm::errs() << "      Return IS refactorable (pointer or reference), saving...\n";
              }
              saveCandidate(usr, ReturnIndex, FD->getNameAsString());
            }
          }
        }
      }
    }

    // Check parameters of this function (Interface parameters)
    for (unsigned i = 0; i < FD->getNumParams(); ++i) {
      const ParmVarDecl *PVD = FD->getParamDecl(i);
      std::string Key = QualName + "::" + PVD->getNameAsString();
      if (InterfaceRefactors.count(Key)) {
        SmallString<128> Buf;
        if (!index::generateUSRForDecl(PVD, Buf)) {
          for (unsigned idx : InterfaceRefactors[Key]) {
            saveCandidate(std::string(Buf.str()), idx, Key);
          }
        }
      }
    }

    if (InterfaceOnly) {
      return;
    }

    if (!FD->hasBody()) {
      return;
    }

    /* Skip functions where any redeclaration has a refactorable (pointer)
     * return type or parameter type whose tokens are inside a macro body.
     * Refactoring such tokens produces incorrect edits because source
     * locations map back to macro arguments rather than the actual tokens
     * (e.g. NODE_DEFINE(Foo) would become NODE_DEFINE(&Foo)). */
    {
      bool hasMacroSignature = false;
      for (const FunctionDecl *RD : FD->redecls()) {
        if (RD->getReturnType()->isPointerType() &&
            RD->getReturnTypeSourceRange().getBegin().isMacroID())
        {
          hasMacroSignature = true;
          break;
        }
        for (unsigned i = 0; i < RD->getNumParams(); ++i) {
          const ParmVarDecl *P = RD->getParamDecl(i);
          if (P->getType()->isPointerType() && P->getTypeSourceInfo()) {
            /* Check if the pointer sigil (*) itself is inside a macro.
             * We don't check getBeginLoc() because attribute macros like
             * ccl_private that expand to nothing would false-positive. */
            TypeLoc TL = P->getTypeSourceInfo()->getTypeLoc();
            while (auto QTL = TL.getAs<QualifiedTypeLoc>()) {
              TL = QTL.getUnqualifiedLoc();
            }
            if (auto PTL = TL.getAs<PointerTypeLoc>()) {
              if (PTL.getSigilLoc().isMacroID()) {
                hasMacroSignature = true;
                break;
              }
            }
          }
        }
        if (hasMacroSignature) {
          break;
        }
      }
      if (hasMacroSignature) {
        if (Verbose) {
          llvm::errs() << "  Skipping function with macro-expanded pointer signature: "
                       << FD->getQualifiedNameAsString() << "\n";
        }
        return;
      }
    }

    SmallString<128> BufUSR;
    const FunctionDecl *CanonicalFD = FD->getCanonicalDecl();
    bool addressTaken = false;
    if (!index::generateUSRForDecl(CanonicalFD, BufUSR)) {
      std::string usr = std::string(BufUSR.str());
      {
        std::lock_guard<std::mutex> Lock(AddressTakenMutex);
        if (FunctionsWithAddressTaken.count(usr)) {
          addressTaken = true;
        }
      }
    }

    // Local Variables
    LocalScanner LocalScanner(this, FD, Context);
    LocalScanner.TraverseStmt(FD->getBody());

    // Skip explicit template specializations and virtual methods for ptr-to-ref.
    bool skipPtrToRef = (FD->getTemplateSpecializationKind() == TSK_ExplicitSpecialization);
    if (!skipPtrToRef) {
      if (const CXXMethodDecl *MD = dyn_cast<CXXMethodDecl>(FD)) {
        if (MD->isVirtual()) {
          for (const CXXMethodDecl *Overridden : MD->overridden_methods()) {
            SourceLocation Loc = Overridden->getLocation();
            if (Loc.isValid() && !shouldProcess(SM, SM.getExpansionLoc(Loc))) {
              skipPtrToRef = true;
              break;
            }
          }
          if (!skipPtrToRef && !MD->size_overridden_methods() &&
              !isa<CXXDestructorDecl>(MD)) {
            skipPtrToRef = true;
          }
        }
      }
    }

    QualType RT = FD->getReturnType();
    if (EnablePtrToRef && !addressTaken && !skipPtrToRef && RT->isPointerType() &&
        IsRefactorableReturn(FD) &&
        !RT->getPointeeType()->isPointerType() && !RT->getPointeeType()->isReferenceType() &&
        !RT->getPointeeType()->isCharType())
    {
      ReturnChecker RC;
      RC.TraverseStmt(FD->getBody());

      if (RC.HasReturn && RC.IsSafe) {
        BufUSR.clear();
        if (!index::generateUSRForDecl(FD, BufUSR)) {
          std::string usr = std::string(BufUSR.str());
          if (SeenCandidates.find({usr, ReturnIndex}) == SeenCandidates.end()) {
            saveCandidate(usr, ReturnIndex, FD->getNameAsString());
            SeenCandidates.insert({usr, ReturnIndex});
          }
        }
      }
    }

    if (const CXXMethodDecl *MD = dyn_cast<CXXMethodDecl>(FD)) {
      if (MD->getOverloadedOperator() == OO_Call) {
        // Allow processing lambdas and other call operators
      }
    }

    if (auto *Pattern = FD->getTemplateInstantiationPattern()) {
      if (!shouldProcess(SM, SM.getExpansionLoc(Pattern->getLocation()))) {
        return;
      }
    }

    std::unique_ptr<CFG> Cfg = CFG::buildCFG(FD, FD->getBody(), Context, CFG::BuildOptions());

    if (Verbose) {
      llvm::errs() << "  EnablePtrToRef=" << EnablePtrToRef << " Cfg=" << (Cfg ? "yes" : "no")
                   << " addressTaken=" << addressTaken << " skipPtrToRef=" << skipPtrToRef << "\n";
    }
    if (EnablePtrToRef && Cfg && !addressTaken && !skipPtrToRef) {
      CFGPostDomTree PDT;
      PDT.buildDominatorTree(Cfg.get());

      CFGBlock *Entry = &Cfg->getEntry();

      for (unsigned i = 0; i < FD->getNumParams(); ++i) {
        const ParmVarDecl *Param = FD->getParamDecl(i);
        QualType QT = Param->getType();

        if (Verbose) {
          llvm::errs() << "  Param " << i << ": " << Param->getNameAsString()
                       << " type=" << QT.getAsString() << "\n";
        }

        if (!QT->isPointerType()) {
          continue;
        }
        if (QT->getPointeeType()->isPointerType() || QT->getPointeeType()->isReferenceType()) {
          continue;
        }
        // Skip char pointers — they typically represent C strings, not
        // single-object pointers, so converting to reference is wrong.
        if (QT->getPointeeType()->isCharType()) {
          continue;
        }

        if (!IsRefactorable(Param)) {
          if (Verbose) {
            llvm::errs() << "    Not refactorable: " << Param->getNameAsString() << "\n";
          }
          continue;
        }

        SafetyChecker Checker(Param, Context);
        Checker.TraverseStmt(FD->getBody());
        if (!Checker.IsSafe) {
          if (Verbose) {
            llvm::errs() << "    Unsafe parameter: " << Param->getNameAsString() << "\n";
          }
          continue;
        }

        /* Skip pass-through-only parameters: if the pointer is only ever
         * passed as an argument to other functions without being directly
         * dereferenced or accessed, don't convert it. The conversion will
         * propagate naturally when those callees are converted. */
        if (!Checker.HasDirectUse) {
          if (Verbose) {
            llvm::errs() << "  Skipping pass-through-only parameter: "
                         << Param->getNameAsString() << "\n";
          }
          continue;
        }

        bool isEligible = false;

        /* Check for unconditional dereference in a dominating block. */
        for (CFG::iterator B = Cfg->begin(), BEnd = Cfg->end(); B != BEnd; ++B) {
          CFGBlock *Block = *B;

          if (!PDT.dominates(Block, Entry)) {
            continue;
          }

          for (CFGBlock::iterator I = Block->begin(), IEnd = Block->end(); I != IEnd; ++I) {
            if (auto CS = I->getAs<CFGStmt>()) {
              const Stmt *S = CS->getStmt();

              if (isDereferenceOf(S, Param)) {
                isEligible = true;
                goto Found;
              }
            }
          }
        }

        /* Also accept parameters that have direct uses (dereference/member
         * access) even if they're not in a dominating block, as long as
         * the code doesn't contain explicit null checks.  If there are
         * null checks, the pointer genuinely can be null and converting
         * to a reference would be incorrect. */
        if (!isEligible && Checker.HasDirectUse && !Checker.HasNullCheck) {
          isEligible = true;
        }

        if (!isEligible) {
          SmallString<128> Buf;
          const FunctionDecl *CanonicalFD = FD->getCanonicalDecl();
          if (!index::generateUSRForDecl(CanonicalFD, Buf)) {
            std::string usr = std::string(Buf.str());
            if (ParamHasSafeCall.count({usr, i}) && !ParamUnsafe.count({usr, i})) {
              isEligible = true;
            }
          }
        }

      Found:
        if (isEligible) {
          auto saveAll = [&](const FunctionDecl *TargetFD, unsigned idx) {
            SmallString<128> Buf;
            if (!index::generateUSRForDecl(TargetFD, Buf)) {
              std::string usr = std::string(Buf.str());
              if (SeenCandidates.find({usr, idx}) == SeenCandidates.end()) {
                saveCandidate(usr, idx, TargetFD->getNameAsString());
                SeenCandidates.insert({usr, idx});
              }
            }
          };

          // skipPtrToRef already handles virtual methods and template specializations.
          saveAll(FD, i);

          if (const CXXMethodDecl *MD = dyn_cast<CXXMethodDecl>(FD)) {
            for (const CXXMethodDecl *Overridden : MD->overridden_methods()) {
              saveAll(Overridden, i);
            }
          }
        }
      }
    }

    // Check for const correctness - Independent of addressTaken
    if (EnableConst && !addressTaken) {
      for (unsigned i = 0; i < FD->getNumParams(); ++i) {
        const ParmVarDecl *Param = FD->getParamDecl(i);
        QualType QT = Param->getType();

        if (!QT->isPointerType() && !QT->isReferenceType()) {
          continue;
        }
        if (QT->getPointeeType().isConstQualified()) {
          continue;
        }
        if (QT->getPointeeType()->isPointerType()) {
          continue;
        }
        // Skip function pointers (const on function type is meaningless)
        if (QT->getPointeeType()->isFunctionType()) {
          continue;
        }

        // Skip rvalue references
        if (QT->isRValueReferenceType()) {
          continue;
        }

        // Skip known unsafe parameters
        SmallString<128> BufUSR;
        if (!index::generateUSRForDecl(FD->getCanonicalDecl(), BufUSR)) {
          if (ConstUnsafeParams.count({std::string(BufUSR.str()), i})) {
            continue;
          }
        }

        if (!matchTargetType(QT->getPointeeType())) {
          continue;
        }

        ConstChecker Checker(Param, FD, Context);
        Checker.TraverseDecl(const_cast<FunctionDecl *>(FD));
        if (Checker.IsConstSafe) {
          auto saveAll = [&](const FunctionDecl *TargetFD, unsigned idx) {
            SmallString<128> Buf;
            if (!index::generateUSRForDecl(TargetFD, Buf)) {
              saveConstCandidate(std::string(Buf.str()), idx);
            }
          };

          // For virtual methods, check that all related methods (overridden
          // base and overriding derived) are in the current translation unit.
          // If any are external, skip to avoid signature mismatches.
          bool skipDueToVirtual = false;
          if (const CXXMethodDecl *MD = dyn_cast<CXXMethodDecl>(FD)) {
            if (MD->isVirtual()) {
              // Check overridden base methods
              for (const CXXMethodDecl *Overridden : MD->overridden_methods()) {
                SourceLocation Loc = Overridden->getLocation();
                if (Loc.isValid() && !shouldProcess(SM,SM.getExpansionLoc(Loc))) {
                  skipDueToVirtual = true;
                  break;
                }
              }
              // For base virtual methods, we can't see derived overrides
              // from the base's TU. Skip unless this is a final override.
              if (!skipDueToVirtual && !MD->size_overridden_methods() && MD->isVirtual() &&
                  !isa<CXXDestructorDecl>(MD)) {
                // This is a base virtual declaration (no overridden methods).
                // Derived overrides may exist in other TUs.
                skipDueToVirtual = true;
              }
              if (skipDueToVirtual && Verbose) {
                llvm::errs() << "  Skipping const for virtual method param " << i
                             << ": related methods may be in other TUs\n";
              }
            }
          }

          if (!skipDueToVirtual) {
            saveAll(FD, i);
            if (const CXXMethodDecl *MD = dyn_cast<CXXMethodDecl>(FD)) {
              for (const CXXMethodDecl *Overridden : MD->overridden_methods()) {
                saveAll(Overridden, i);
              }
            }
          }
        } else {
           SmallString<128> Buf;
           if (!index::generateUSRForDecl(FD->getCanonicalDecl(), Buf)) {
             std::lock_guard<std::mutex> Lock(ConstUnsafeMutex);
             ConstUnsafeParams.insert({std::string(Buf.str()), i});
           }
        }
      }
    }
  }

  bool isDereferenceOf(const Stmt *S, const ValueDecl *Target)
  {
    struct Finder : public RecursiveASTVisitor<Finder> {
      const ValueDecl *Target;
      bool Found = false;
      Finder(const ValueDecl *T) : Target(T) {}
      bool VisitUnaryOperator(UnaryOperator *UO)
      {
        if (UO->getOpcode() == UO_Deref && isUseOf(UO->getSubExpr(), Target)) {
          Found = true;
          return false;
        }
        return true;
      }
      bool VisitMemberExpr(MemberExpr *ME)
      {
        if (ME->isArrow() && isUseOf(ME->getBase(), Target)) {
          Found = true;
          return false;
        }
        return true;
      }
      bool TraverseBinaryOperator(BinaryOperator *S)
      {
        if (S->isLogicalOp()) {
          TraverseStmt(S->getLHS());
          return true;
        }
        return RecursiveASTVisitor<Finder>::TraverseBinaryOperator(S);
      }
      bool TraverseConditionalOperator(ConditionalOperator *S)
      {
        TraverseStmt(S->getCond());
        return true;
      }
      bool TraverseLambdaExpr(LambdaExpr * /*LE*/)
      {
        return true;
      }
      bool TraverseUnaryExprOrTypeTraitExpr(UnaryExprOrTypeTraitExpr * /*S*/)
      {
        return true;
      }
      bool isUseOf(const Expr *E, const ValueDecl *T)
      {
        if (!E) {
          return false;
        }
        E = E->IgnoreParenImpCasts();
        if (const DeclRefExpr *DRE = dyn_cast<DeclRefExpr>(E)) {
          return DRE->getDecl() == T;
        }
        return false;
      }
    } F(Target);
    F.TraverseStmt(const_cast<Stmt *>(S));
    return F.Found;
  }

  bool isUseOf(const Expr *E, const ValueDecl *Target)
  {
    if (!E) {
      return false;
    }
    E = E->IgnoreParenImpCasts();
    if (const DeclRefExpr *DRE = dyn_cast<DeclRefExpr>(E)) {
      return DRE->getDecl() == Target;
    }
    return false;
  }

 private:
  std::set<Candidate> SeenCandidates;

  class LocalScanner : public RecursiveASTVisitor<LocalScanner> {
   public:
    LocalScanner(AnalysisCallback *Parent, const FunctionDecl *FD, ASTContext *Context)
        : Parent(Parent), FD(FD), Context(Context)
    {
    }

    bool VisitVarDecl(VarDecl *VD)
    {
      if (!VD->hasInit()) {
        return true;
      }

      // Skip range-based for loop variables
      auto Parents = Context->getParents(*VD);
      if (!Parents.empty()) {
        const Stmt *ParentStmt = Parents[0].get<Stmt>();
        if (ParentStmt && isa<DeclStmt>(ParentStmt)) {
          auto GrandParents = Context->getParents(*ParentStmt);
          if (!GrandParents.empty()) {
            const Stmt *GrandParentStmt = GrandParents[0].get<Stmt>();
            if (GrandParentStmt) {
              if (const CXXForRangeStmt *FRS = dyn_cast<CXXForRangeStmt>(GrandParentStmt)) {
                if (FRS->getLoopVariable() == VD) {
                  return true;
                }
              }
            }
          }
        }
      }

      QualType QT = VD->getType();
      if (!QT->isPointerType()) {
        return true;
      }

      // Check for const safety
      if (EnableConst && !QT->getPointeeType().isConstQualified()) {
        if (!QT->getPointeeType()->isPointerType() && !QT->isRValueReferenceType() &&
            !QT->getPointeeType()->isFunctionType()) {
          SmallString<128> BufUSR;
          bool alreadyUnsafe = false;
          if (!index::generateUSRForDecl(VD, BufUSR)) {
            if (ConstUnsafeParams.count({std::string(BufUSR.str()), LocalIndex})) {
              alreadyUnsafe = true;
            }
          }

          if (!alreadyUnsafe) {
            ConstChecker CChecker(VD, FD, Context);
            CChecker.TraverseDecl(const_cast<FunctionDecl *>(FD));
            if (CChecker.IsConstSafe) {
              if (BufUSR.empty()) index::generateUSRForDecl(VD, BufUSR);
              if (!BufUSR.empty()) {
                saveConstCandidate(std::string(BufUSR.str()), LocalIndex);
              }
            } else {
               if (!BufUSR.empty()) {
                 std::lock_guard<std::mutex> Lock(ConstUnsafeMutex);
                 ConstUnsafeParams.insert({std::string(BufUSR.str()), LocalIndex});
               }
            }
          }
        }
      }

      if (!EnablePtrToRef) {
        return true;
      }

      if (!IsRefactorable(VD)) {
        return true;
      }

      if (QT->getPointeeType()->isPointerType() || QT->getPointeeType()->isReferenceType()) {
        return true;
      }

      const Expr *Init = VD->getInit();
      if (!Init) {
        return true;
      }
      Init = Init->IgnoreParenImpCasts();
      if (isa<CXXNullPtrLiteralExpr>(Init) || isa<GNUNullExpr>(Init)) {
        return true;
      }
      if (const UnaryOperator *UO = dyn_cast<UnaryOperator>(Init)) {
        if (UO->getOpcode() != UO_AddrOf) {
          return true;
        }
      }
      else if (isa<CallExpr>(Init) || isa<CXXNewExpr>(Init) || isa<CXXThisExpr>(Init)) {
        // Accept these
      }
      else {
        return true;
      }

      AssignmentChecker AssignCheck(VD);
      AssignCheck.TraverseStmt(FD->getBody());
      if (AssignCheck.IsReassigned) {
        return true;
      }

      SafetyChecker Checker(VD, Context);
      Checker.TraverseStmt(FD->getBody());
      if (!Checker.IsSafe) {
        return true;
      }

      /* Skip pass-through-only local pointers. */
      if (!Checker.HasDirectUse) {
        return true;
      }

      if (!Parent->isDereferenceOf(FD->getBody(), VD)) {
        return true;
      }

      SmallString<128> BufUSR;
      if (!index::generateUSRForDecl(VD, BufUSR)) {
        std::string usr = std::string(BufUSR.str());
        if (Parent->SeenCandidates.find({usr, LocalIndex}) == Parent->SeenCandidates.end()) {
          saveCandidate(usr, LocalIndex, VD->getNameAsString());
          Parent->SeenCandidates.insert({usr, LocalIndex});
        }
      }

      return true;
    }

   private:
    AnalysisCallback *Parent;
    const FunctionDecl *FD;
    ASTContext *Context;
  };
};

// --- Refactor Phase ---

bool isArgumentToRefactoredParam(const Expr *E, ASTContext *Context)
{
  auto Parents = Context->getParents(*E);
  const Expr *Current = E;
  while (!Parents.empty()) {
    const Stmt *P = Parents[0].get<Stmt>();
    if (!P) {
      break;
    }
    if (const CallExpr *CE = dyn_cast<CallExpr>(P)) {
      for (unsigned i = 0; i < CE->getNumArgs(); ++i) {
        if (CE->getArg(i) == Current) {
          if (const FunctionDecl *Callee = CE->getDirectCallee()) {
            if (isCandidateOrOverride(Callee, i)) {
              return true;
            }
          }
          break;
        }
      }
      return false;
    }
    if (const CXXConstructExpr *CE = dyn_cast<CXXConstructExpr>(P)) {
      for (unsigned i = 0; i < CE->getNumArgs(); ++i) {
        if (CE->getArg(i) == Current) {
          if (const CXXConstructorDecl *CD = CE->getConstructor()) {
            if (isCandidateOrOverride(CD, i)) {
              return true;
            }
          }
          break;
        }
      }
      return false;
    }
    if (isa<ImplicitCastExpr>(P) || isa<ParenExpr>(P)) {
      Current = cast<Expr>(P);
      Parents = Context->getParents(*P);
      continue;
    }
    break;
  }
  return false;
}

void fixReferenceUsage(const Expr *E,
                       SourceManager &SM,
                       ASTContext *Context,
                       bool IsReturnRefactored = false)
{
  QualType T = E->getType();
  if (!T->isPointerType()) {
    return;
  }

  if (Verbose) {
    llvm::errs() << "fixReferenceUsage for expr: ";
    E->printPretty(llvm::errs(), nullptr, Context->getPrintingPolicy());
    llvm::errs() << "\n";
  }

  const Stmt *ParentStmt = nullptr;
  const Decl *ParentDecl = nullptr;
  auto Parents = Context->getParents(*E);

  while (!Parents.empty()) {
    const Stmt *P = Parents[0].get<Stmt>();
    if (P) {
      if (isa<ParenExpr>(P) || isa<ImplicitCastExpr>(P) || isa<FullExpr>(P)) {
        Parents = Context->getParents(*P);
        continue;
      }
      ParentStmt = P;
    }
    else {
      ParentDecl = Parents[0].get<Decl>();
    }
    break;
  }

  if (ParentStmt) {
    if (const UnaryOperator *UO = dyn_cast<UnaryOperator>(ParentStmt)) {
      if (UO->getOpcode() == UO_Deref) {
        SourceLocation OpLoc = SM.getSpellingLoc(UO->getOperatorLoc());
        if (OpLoc.isValid() && shouldProcess(SM,OpLoc)) {
          addReplacement(Replacement(SM, OpLoc, 1, ""));
          return;
        }
      }
    }

    if (const MemberExpr *ME = dyn_cast<MemberExpr>(ParentStmt)) {
      if (ME->isArrow()) {
        SourceLocation OpLoc = SM.getSpellingLoc(ME->getOperatorLoc());
        if (OpLoc.isValid() && shouldProcess(SM,OpLoc)) {
          addReplacement(Replacement(SM, OpLoc, 2, "."));
          return;
        }
      }
    }

    if (IsReturnRefactored && isa<ReturnStmt>(ParentStmt)) {
      return;
    }

    if (isa<CStyleCastExpr>(ParentStmt) || isa<CXXReinterpretCastExpr>(ParentStmt)) {
      SourceLocation Loc = SM.getSpellingLoc(E->getBeginLoc());
      if (Loc.isValid() && shouldProcess(SM,Loc)) {
        addReplacement(Replacement(SM, Loc, 0, "&"));
        return;
      }
    }
  }

  if (ParentDecl) {
    if (const VarDecl *VD = dyn_cast<VarDecl>(ParentDecl)) {
      if (VD->getType()->isPointerType()) {
        SmallString<128> Buf;
        bool vdRefactored = false;
        if (!index::generateUSRForDecl(VD, Buf)) {
          if (isCandidate(std::string(Buf.str()), LocalIndex)) {
            vdRefactored = true;
          }
        }

        if (!vdRefactored) {
          SourceLocation Loc = SM.getSpellingLoc(E->getBeginLoc());
          if (Loc.isValid() && shouldProcess(SM,Loc)) {
            addReplacement(Replacement(SM, Loc, 0, "&"));
            return;
          }
        }
        else {
          return;
        }
      }
    }
  }

  if (isArgumentToRefactoredParam(E, Context)) {
    return;
  }

  SourceLocation Loc = SM.getSpellingLoc(E->getBeginLoc());
  if (Loc.isValid() && shouldProcess(SM,Loc)) {
    addReplacement(Replacement(SM, Loc, 0, "&"));
  }
}

void fixPointerUsage(const Expr * /*E*/, SourceManager & /*SMA*/, ASTContext * /*Context*/)
{
  // Do nothing if it should be a pointer and it is a pointer.
  // Reverting reference to pointer is not fully supported yet.
}

class RefactorBodyVisitor : public RecursiveASTVisitor<RefactorBodyVisitor> {
 public:
  RefactorBodyVisitor(SourceManager &SM, ASTContext *Context, bool IsReturnRefactored)
      : SM(SM), Context(Context), IsReturnRefactored(IsReturnRefactored)
  {
  }

  bool isLambdaCapture(const DeclRefExpr *DRE)
  {
    auto Parents = Context->getParents(*DRE);
    if (Parents.empty()) {
      return false;
    }
    const Stmt *Parent = Parents[0].get<Stmt>();
    if (const LambdaExpr *LE = dyn_cast_or_null<LambdaExpr>(Parent)) {
      for (auto I = LE->capture_init_begin(), E = LE->capture_init_end(); I != E; ++I) {
        if (*I == DRE) {
          return true;
        }
      }
    }
    return false;
  }

  bool TraverseLambdaExpr(LambdaExpr *LE)
  {
    for (auto C = LE->capture_begin(), E = LE->capture_end(); C != E; ++C) {
      if (C->isImplicit()) {
        continue;
      }
      if (C->capturesVariable()) {
        // Skip explicit captures for now as they are handled by VisitDeclRefExpr
        // but we might need to be careful about their locations.
      }
    }

    for (auto I = LE->capture_init_begin(), E = LE->capture_init_end(); I != E; ++I) {
      // capture_init contains the initialization expression for each capture.
      // For implicit captures, this is often a DeclRefExpr to the captured variable.
      // We want to skip these to avoid adding '&' to the lambda's intro.
      if (*I && isa<DeclRefExpr>((*I)->IgnoreParenImpCasts())) {
        continue;
      }
      TraverseStmt(*I);
    }

    TraverseStmt(LE->getBody());
    return true;
  }

  bool VisitDeclRefExpr(DeclRefExpr *DRE)
  {
    if (isLambdaCapture(DRE)) {
      return true;
    }
    if (const ValueDecl *VD = DRE->getDecl()) {
      std::string usr;
      unsigned idx = LocalIndex;

      if (const ParmVarDecl *PVD = dyn_cast<ParmVarDecl>(VD)) {
        if (const FunctionDecl *FD = dyn_cast<FunctionDecl>(PVD->getDeclContext())) {
          if (isCandidateOrOverride(FD, PVD->getFunctionScopeIndex())) {
            fixReferenceUsage(DRE, SM, Context, IsReturnRefactored);
            return true;
          }
          fixPointerUsage(DRE, SM, Context);
          return true;
        }
      }
      else {
        SmallString<128> Buf;
        if (!index::generateUSRForDecl(VD, Buf)) {
          usr = std::string(Buf.str());
          idx = LocalIndex;
        }
      }

      if (!usr.empty()) {
        if (isCandidate(usr, idx)) {
          fixReferenceUsage(DRE, SM, Context, IsReturnRefactored);
        }
        else {
          fixPointerUsage(DRE, SM, Context);
        }
      }
    }
    return true;
  }

  bool VisitCallExpr(CallExpr *CE)
  {
    const FunctionDecl *FD = CE->getDirectCallee();
    if (Verbose && FD) {
      llvm::errs() << "Encountered call to: " << FD->getNameAsString() << "\n";
    }
    if (!FD) {
      Expr *Callee = CE->getCallee()->IgnoreParenImpCasts();
      if (DeclRefExpr *DRE = dyn_cast<DeclRefExpr>(Callee)) {
        FD = dyn_cast_or_null<FunctionDecl>(DRE->getDecl());
      }
    }

    if (FD) {
      if (Verbose) {
        SmallString<128> Buf;
        if (!index::generateUSRForDecl(FD, Buf)) {
          llvm::errs() << "Call to " << FD->getNameAsString() << " USR: " << Buf.str() << "\n";
        }
      }

      for (unsigned i = 0; i < FD->getNumParams(); ++i) {
        if (isCandidateOrOverride(FD, i)) {
          if (Verbose) {
            llvm::errs() << "  Refactoring arg " << i << "\n";
          }
          if (i < CE->getNumArgs()) {
            refactorArg(CE->getArg(i));
          }
        }
      }

      if (isCandidateOrOverride(FD, ReturnIndex)) {
        fixReferenceUsage(CE, SM, Context, IsReturnRefactored);
      }
      else {
        fixPointerUsage(CE, SM, Context);
      }
    }
        else {
          Expr *Callee = CE->getCallee()->IgnoreParenImpCasts();
    
          // Check for Typedefs
          QualType QT = Callee->getType();
          const Type *T = QT.getTypePtr();
    
          while (T) {
            if (const TypedefType *TT = T->getAs<TypedefType>()) {
              std::string Key = TT->getDecl()->getNameAsString();
              if (InterfaceRefactors.count(Key)) {
                if (Verbose) {
                  llvm::errs() << "  Refactoring call via typedef: " << Key << "\n";
                }
                for (unsigned idx : InterfaceRefactors[Key]) {
                  if (idx < CE->getNumArgs()) {
                    refactorArg(CE->getArg(idx));
                  }
                }
              }
              T = TT->getDecl()->getUnderlyingType().getTypePtr();
              continue;
            }        if (T->isPointerType() || T->isReferenceType()) {
          T = T->getPointeeType().getTypePtr();
          continue;
        }

        break;
      }

      // Check for MemberExpr (Struct::Field)
      if (const MemberExpr *ME = dyn_cast<MemberExpr>(Callee)) {
        if (const ValueDecl *VD = ME->getMemberDecl()) {
          std::string Key = getInterfaceKey(VD);
          if (!Key.empty() && InterfaceRefactors.count(Key)) {
            if (Verbose) {
              llvm::errs() << "  Refactoring call via member: " << Key << "\n";
            }
            for (unsigned idx : InterfaceRefactors[Key]) {
              if (idx < CE->getNumArgs()) {
                refactorArg(CE->getArg(idx));
              }
            }
          }
        }
      }
    }
    return true;
  }

  bool VisitCXXConstructExpr(CXXConstructExpr *CE)
  {
    const CXXConstructorDecl *CD = CE->getConstructor();
    if (Verbose && CD) {
      llvm::errs() << "Encountered constructor call to: " << CD->getNameAsString() << "\n";
    }

    if (CD) {
      for (unsigned i = 0; i < CD->getNumParams(); ++i) {
        if (isCandidateOrOverride(CD, i)) {
          if (Verbose) {
            llvm::errs() << "  Refactoring arg " << i << "\n";
          }
          if (i < CE->getNumArgs()) {
            refactorArg(CE->getArg(i));
          }
        }
      }
    }
    return true;
  }

  bool VisitRecoveryExpr(RecoveryExpr *RE)
  {
    if (Verbose) {
      llvm::errs() << "Encountered RecoveryExpr\n";
      for (const Expr *Sub : RE->subExpressions()) {
        llvm::errs() << "  Sub-expression type: " << Sub->getStmtClassName() << "\n";
      }
    }

    const UnresolvedLookupExpr *ULE = nullptr;
    const DeclRefExpr *CalleeExpr = nullptr;

    for (const Expr *Sub : RE->subExpressions()) {
      if (const CallExpr *CE = dyn_cast<CallExpr>(Sub)) {
        VisitCallExpr(const_cast<CallExpr *>(CE));
      }
      if (const UnresolvedLookupExpr *E = dyn_cast<UnresolvedLookupExpr>(Sub)) {
        ULE = E;
      }
      if (const DeclRefExpr *E = dyn_cast<DeclRefExpr>(Sub)) {
        if (isa<FunctionDecl>(E->getDecl())) {
          CalleeExpr = E;
          break;
        }
        if (!CalleeExpr && isa<VarDecl>(E->getDecl())) {
          CalleeExpr = E;
        }
      }
    }

    if (ULE) {
      if (Verbose) {
        llvm::errs() << "  Found UnresolvedLookupExpr: " << ULE->getName().getAsString() << "\n";
      }
      // RecoveryExpr subexpressions contain the arguments after the lookup expr
      bool FoundULE = false;
      unsigned ArgIdx = 0;
      for (const Expr *Sub : RE->subExpressions()) {
        if (Sub == ULE) {
          FoundULE = true;
          continue;
        }
        if (FoundULE) {
          // This is likely an argument
          for (auto *D : ULE->decls()) {
            if (const FunctionDecl *FD = dyn_cast<FunctionDecl>(D)) {
              SmallString<128> Buf;
              if (!index::generateUSRForDecl(FD, Buf)) {
                std::string usr = std::string(Buf.str());
                if (isCandidate(usr, ArgIdx)) {
                  if (Verbose) {
                    llvm::errs() << "    Refactoring unresolved arg " << ArgIdx << " for "
                                 << FD->getNameAsString() << "\n";
                  }
                  refactorArg(Sub);
                }
              }
            }
          }
          ArgIdx++;
        }
      }
    }
    else if (CalleeExpr) {
      if (const FunctionDecl *FD = dyn_cast<FunctionDecl>(CalleeExpr->getDecl())) {
        SmallString<128> Buf;
        if (!index::generateUSRForDecl(FD, Buf)) {
          std::string usr = std::string(Buf.str());

          if (Verbose) {
            llvm::errs() << "  Found DeclRefExpr for: " << FD->getNameAsString() << "\n";
          }

          bool FoundCallee = false;
          unsigned ArgIdx = 0;
          for (const Expr *Sub : RE->subExpressions()) {
            if (Sub == CalleeExpr) {
              FoundCallee = true;
              continue;
            }
            if (FoundCallee) {
              if (isCandidate(usr, ArgIdx)) {
                if (Verbose) {
                  llvm::errs() << "    Refactoring recovered arg " << ArgIdx << " for "
                               << FD->getNameAsString() << "\n";
                }
                refactorArg(Sub);
              }
              ArgIdx++;
            }
          }
        }
      }
      else if (const ValueDecl *VD = dyn_cast<ValueDecl>(CalleeExpr->getDecl())) {
        // Check for function pointer variable matching InterfaceRefactors
        QualType QT = VD->getType();
        const Type *T = QT.getTypePtr();
        std::string MatchedKey = "";

        while (T) {
          if (const TypedefType *TT = T->getAs<TypedefType>()) {
            std::string Key = TT->getDecl()->getNameAsString();
            if (InterfaceRefactors.count(Key)) {
              MatchedKey = Key;
              break;
            }
            T = TT->getDecl()->getUnderlyingType().getTypePtr();
            continue;
          }
          if (T->isPointerType() || T->isReferenceType()) {
            T = T->getPointeeType().getTypePtr();
            continue;
          }
          break;
        }

        if (!MatchedKey.empty()) {
          if (Verbose) {
            llvm::errs() << "  Found DeclRefExpr for typedef: " << MatchedKey << "\n";
          }
          bool FoundCallee = false;
          unsigned ArgIdx = 0;
          for (const Expr *Sub : RE->subExpressions()) {
            if (Sub == CalleeExpr) {
              FoundCallee = true;
              continue;
            }
            if (FoundCallee) {
              for (unsigned idx : InterfaceRefactors[MatchedKey]) {
                if (idx == ArgIdx) {
                  if (Verbose) {
                    llvm::errs() << "    Refactoring recovered arg " << ArgIdx << " via typedef "
                                 << MatchedKey << "\n";
                  }
                  refactorArg(Sub);
                }
              }
              ArgIdx++;
            }
          }
        }
      }
    }

    return true;
  }

  void refactorArg(const Expr *Arg)
  {
    if (!Arg) {
      return;
    }
    const Expr *Stripped = Arg->IgnoreParenImpCasts();

    if (const UnaryOperator *UO = dyn_cast<UnaryOperator>(Stripped)) {
      if (UO->getOpcode() == UO_AddrOf) {
        SourceLocation OpLoc = SM.getSpellingLoc(UO->getOperatorLoc());
        if (OpLoc.isValid() && shouldProcess(SM, OpLoc)) {
          addReplacement(Replacement(SM, OpLoc, 1, ""));
          return;
        }
      }
    }

    if (Arg->getType()->isPointerType()) {
      if (const DeclRefExpr *DRE = dyn_cast<DeclRefExpr>(Stripped)) {
        if (const ValueDecl *VD = DRE->getDecl()) {
          std::string usr;
          unsigned idx = LocalIndex;
          if (const ParmVarDecl *PVD = dyn_cast<ParmVarDecl>(VD)) {
            if (const FunctionDecl *FD = dyn_cast<FunctionDecl>(PVD->getDeclContext())) {
              SmallString<128> Buf;
              if (!index::generateUSRForDecl(FD, Buf)) {
                usr = std::string(Buf.str());
                idx = PVD->getFunctionScopeIndex();
              }
            }
          }
          else {
            SmallString<128> Buf;
            if (!index::generateUSRForDecl(VD, Buf)) {
              usr = std::string(Buf.str());
              idx = LocalIndex;
            }
          }

          if (!usr.empty() && isCandidate(usr, idx)) {
            return;
          }
        }
      }

      if (const CallExpr *CE = dyn_cast<CallExpr>(Stripped)) {
        if (const FunctionDecl *FD = CE->getDirectCallee()) {
          SmallString<128> Buf;
          if (!index::generateUSRForDecl(FD, Buf)) {
            if (isCandidate(std::string(Buf.str()), ReturnIndex)) {
              return;
            }
          }
        }
      }

      dereferenceExpr(Stripped, SM, Context);
    }
  }

  bool VisitVarDecl(VarDecl *VD)
  {
    SmallString<128> Buf;
    if (!index::generateUSRForDecl(VD, Buf)) {
      std::string usr = std::string(Buf.str());
      
      if (ConstCandidates.count({usr, LocalIndex}) && !ConstUnsafeParams.count({usr, LocalIndex})) {
           TypeSourceInfo *TSI = VD->getTypeSourceInfo();
           if (TSI) {
               TypeLoc TL = TSI->getTypeLoc();
               if (auto QTL = TL.getAs<QualifiedTypeLoc>()) TL = QTL.getUnqualifiedLoc();
               SourceLocation InsertLoc;
               if (auto PTL = TL.getAs<PointerTypeLoc>()) InsertLoc = PTL.getBeginLoc();
               else if (auto RTL = TL.getAs<ReferenceTypeLoc>()) InsertLoc = RTL.getBeginLoc();
               
               if (InsertLoc.isValid() && shouldProcess(SM,InsertLoc)) {
                   addReplacement(Replacement(SM, InsertLoc, 0, "const "));
               }
           }
      }

      if (isCandidate(usr, LocalIndex)) {
        if (IsRefactorable(VD)) {
          const DeclaratorDecl *DD = cast<DeclaratorDecl>(VD);
          TypeLoc TL = DD->getTypeSourceInfo()->getTypeLoc();
          while (auto QTL = TL.getAs<QualifiedTypeLoc>()) {
            TL = QTL.getUnqualifiedLoc();
          }
          PointerTypeLoc PTL = TL.getAs<PointerTypeLoc>();
          if (PTL.isNull()) {
            return true;
          }
          SourceLocation StarLoc = SM.getSpellingLoc(PTL.getSigilLoc());
          if (StarLoc.isValid() && shouldProcess(SM,StarLoc)) {
            addReplacement(Replacement(SM, StarLoc, 1, "&"));
          }
        }
        if (VD->hasInit()) {
          const Expr *Init = VD->getInit();
          if (Init) {
            Init = Init->IgnoreParenImpCasts();
            if (const UnaryOperator *UO = dyn_cast<UnaryOperator>(Init)) {
              if (UO->getOpcode() == UO_AddrOf) {
                SourceLocation OpLoc = SM.getSpellingLoc(UO->getOperatorLoc());
                if (OpLoc.isValid() && shouldProcess(SM,OpLoc)) {
                  addReplacement(Replacement(SM, OpLoc, 1, ""));
                }
              }
            }
            else {
              bool callRefactored = false;
              if (const CallExpr *CE = dyn_cast<CallExpr>(Init)) {
                const FunctionDecl *Callee = CE->getDirectCallee();
                if (Callee) {
                  SmallString<128> BufCall;
                  if (!index::generateUSRForDecl(Callee, BufCall)) {
                    if (isCandidate(std::string(BufCall.str()), ReturnIndex)) {
                      callRefactored = true;
                    }
                  }
                }
              }

              if (!callRefactored) {
                dereferenceExpr(Init, SM, Context);
              }
            }
          }
        }
      }
    }
    return true;
  }

 private:
  SourceManager &SM;
  ASTContext *Context;
  bool IsReturnRefactored;
};

class ReturnRewriter : public RecursiveASTVisitor<ReturnRewriter> {
 public:
  ReturnRewriter(SourceManager &SM, ASTContext *Context) : SM(SM), Context(Context) {}

  bool VisitReturnStmt(ReturnStmt *RS)
  {
    const Expr *E = RS->getRetValue();
    if (!E) {
      return true;
    }

    E = E->IgnoreParenImpCasts();

    if (const DeclRefExpr *DRE = dyn_cast<DeclRefExpr>(E)) {
      if (const ValueDecl *VD = DRE->getDecl()) {
        SmallString<128> Buf;
        if (!index::generateUSRForDecl(VD, Buf)) {
          std::string usr = std::string(Buf.str());
          auto it = Candidates.lower_bound({usr, 0});
          if (it != Candidates.end() && it->USR == usr) {
            return true;
          }
        }
      }
    }

    if (const UnaryOperator *UO = dyn_cast<UnaryOperator>(E)) {
      if (UO->getOpcode() == UO_AddrOf) {
        SourceLocation OpLoc = SM.getSpellingLoc(UO->getOperatorLoc());
        if (OpLoc.isValid() && shouldProcess(SM,OpLoc)) {
          addReplacement(Replacement(SM, OpLoc, 1, ""));
          return true;
        }
      }
    }

    if (isa<StringLiteral>(E)) {
      return true;
    }

    dereferenceExpr(E, SM, Context);
    return true;
  }

 private:
  SourceManager &SM;
  ASTContext *Context;
};

class RefactorCallback : public MatchFinder::MatchCallback {
 public:
  void run(const MatchFinder::MatchResult &Result) override
  {
    ASTContext *Context = Result.Context;
    SourceManager &SM = *Result.SourceManager;

    if (const FunctionDecl *FD = Result.Nodes.getNodeAs<FunctionDecl>("func")) {
      if (Verbose) {
        llvm::errs() << "Visiting function: " << FD->getNameAsString() << "\n";
      }
      SourceLocation FullLoc = SM.getExpansionLoc(FD->getLocation());
      if (FullLoc.isValid() && !shouldProcess(SM, FullLoc)) {
        return;
      }

      SmallString<128> Buf;
      if (index::generateUSRForDecl(FD, Buf)) {
        return;
      }
      std::string USR = std::string(Buf.str());

      if (Verbose) {
        llvm::errs() << "Refactoring check: " << FD->getNameAsString() << " USR: " << USR << "\n";
      }

      for (unsigned i = 0; i < FD->getNumParams(); ++i) {
        if (isCandidateOrOverride(FD, i)) {
          refactorParam(FD, i, SM, Context);
        }
        if (ConstCandidates.count({USR, i}) && !ConstUnsafeParams.count({USR, i})) {
          refactorConstParam(FD, i, SM, Context);
        }
      }

      bool returnRefactored = false;
      if (isCandidateOrOverride(FD, ReturnIndex)) {
        refactorReturn(FD, SM, Context);
        returnRefactored = true;
      }

      if (FD->isThisDeclarationADefinition() && FD->hasBody()) {
        RefactorBodyVisitor Visitor(SM, Context, returnRefactored);
        if (const CXXConstructorDecl *CD = dyn_cast<CXXConstructorDecl>(FD)) {
          Visitor.TraverseCXXConstructorDecl(const_cast<CXXConstructorDecl *>(CD));
        }
        else {
          Visitor.TraverseStmt(FD->getBody());
        }

        if (returnRefactored) {
          ReturnRewriter RR(SM, Context);
          RR.TraverseStmt(FD->getBody());
        }
      }
    }
    else if (const NamedDecl *ND = Result.Nodes.getNodeAs<NamedDecl>("interface_decl")) {
      SmallString<128> Buf;
      if (index::generateUSRForDecl(ND, Buf)) {
        return;
      }
      std::string USR = std::string(Buf.str());

      for (auto it = Candidates.lower_bound({USR, 0}); it != Candidates.end() && it->USR == USR;
           ++it)
      {
        refactorInterfaceDeclParam(ND, it->ParamIndex, SM);
      }
    }
  }

  void refactorInterfaceDeclParam(const NamedDecl *ND, unsigned Idx, SourceManager &SM)
  {
    const DeclaratorDecl *DD = dyn_cast<DeclaratorDecl>(ND);
    TypeSourceInfo *TSI = nullptr;
    if (DD) {
      TSI = DD->getTypeSourceInfo();
    }
    else {
      const TypedefNameDecl *TND = dyn_cast<TypedefNameDecl>(ND);
      if (TND) {
        TSI = TND->getTypeSourceInfo();
      }
    }
    if (!TSI) {
      return;
    }
    TypeLoc TL = TSI->getTypeLoc();

    // Field/Param is likely a pointer to function, or just a function pointer.
    if (auto PTL = TL.getAs<PointerTypeLoc>()) {
      TL = PTL.getNextTypeLoc();
    }

    if (auto PTL = TL.getAs<ParenTypeLoc>()) {
      TL = PTL.getNextTypeLoc();
    }

    if (auto FPTL = TL.getAs<FunctionProtoTypeLoc>()) {
      if (Idx < FPTL.getNumParams()) {
        ParmVarDecl *Param = FPTL.getParam(Idx);
        if (Param) {
          TypeLoc ParamTL = Param->getTypeSourceInfo()->getTypeLoc();
          if (auto PPTL = ParamTL.getAs<PointerTypeLoc>()) {
            SourceLocation StarLoc = SM.getSpellingLoc(PPTL.getSigilLoc());
            if (StarLoc.isValid() && shouldProcess(SM,StarLoc)) {
              addReplacement(Replacement(SM, StarLoc, 1, "&"));
            }
          }
        }
      }
    }
  }

  void refactorConstParam(const FunctionDecl *FD, unsigned Idx, SourceManager &SM, ASTContext *Context)
  {
    const ParmVarDecl *Param = FD->getParamDecl(Idx);
    if (!Param) return;
    TypeSourceInfo *TSI = Param->getTypeSourceInfo();
    if (!TSI) return;
    TypeLoc TL = TSI->getTypeLoc();

    if (auto QTL = TL.getAs<QualifiedTypeLoc>()) {
      TL = QTL.getUnqualifiedLoc();
    }

    SourceLocation InsertLoc;

    if (auto PTL = TL.getAs<PointerTypeLoc>()) {
      InsertLoc = PTL.getBeginLoc();
    } else if (auto RTL = TL.getAs<ReferenceTypeLoc>()) {
      InsertLoc = RTL.getBeginLoc();
    } else {
      return;
    }

    if (InsertLoc.isValid() && shouldProcess(SM,InsertLoc)) {
      addReplacement(Replacement(SM, InsertLoc, 0, "const "));
    }
  }

  void refactorParam(const FunctionDecl *FD, unsigned Idx, SourceManager &SM, ASTContext *Context)
  {
    const ParmVarDecl *Param = FD->getParamDecl(Idx);
    if (!IsRefactorable(Param)) {
      return;
    }

    const DeclaratorDecl *DD = cast<DeclaratorDecl>(Param);
    TypeLoc TL = DD->getTypeSourceInfo()->getTypeLoc();
    SourceLocation EndLoc;
    if (auto QTL = TL.getAs<QualifiedTypeLoc>()) {
      EndLoc = QTL.getEndLoc();
      TL = QTL.getUnqualifiedLoc();
    }
    PointerTypeLoc PTL = TL.getAs<PointerTypeLoc>();
    if (PTL.isNull()) {
      return;
    }
    SourceLocation StarLoc = SM.getSpellingLoc(PTL.getSigilLoc());
    if (StarLoc.isValid() && shouldProcess(SM,StarLoc)) {
      if (EndLoc.isValid() && EndLoc != PTL.getBeginLoc() &&
          SM.isBeforeInTranslationUnit(StarLoc, EndLoc))
      {
        SourceLocation SpellingEnd = SM.getSpellingLoc(EndLoc);
        unsigned TokenLen = Lexer::MeasureTokenLength(SpellingEnd, SM, Context->getLangOpts());
        unsigned Length = SM.getCharacterData(SpellingEnd) - SM.getCharacterData(StarLoc) +
                          TokenLen;
        if (Verbose) {
          llvm::errs() << "Refactoring qualified pointer: Length=" << Length
                       << " StarLoc=" << StarLoc.printToString(SM)
                       << " EndLoc=" << EndLoc.printToString(SM) << " TokenLen=" << TokenLen
                       << "\n";
        }
        if (Length > 0 && Length < 30) {
          addReplacement(Replacement(SM, StarLoc, Length, "&"));
          return;
        }
      }
      addReplacement(Replacement(SM, StarLoc, 1, "&"));
    }
  }

  void refactorReturn(const FunctionDecl *FD, SourceManager &SM, ASTContext *Context)
  {
    if (!IsRefactorableReturn(FD)) {
      return;
    }
    TypeSourceInfo *TSI = FD->getTypeSourceInfo();
    TypeLoc TL = TSI->getTypeLoc();
    if (auto FTL = TL.getAs<FunctionTypeLoc>()) {
      TypeLoc RTL = FTL.getReturnLoc();
      SourceLocation EndLoc;
      if (auto QTL = RTL.getAs<QualifiedTypeLoc>()) {
        EndLoc = QTL.getEndLoc();
        RTL = QTL.getUnqualifiedLoc();
      }
      PointerTypeLoc PTL = RTL.getAs<PointerTypeLoc>();
      if (PTL.isNull()) {
        return;
      }
      SourceLocation StarLoc = SM.getSpellingLoc(PTL.getSigilLoc());
      if (StarLoc.isValid() && shouldProcess(SM,StarLoc)) {
        if (EndLoc.isValid() && EndLoc != PTL.getBeginLoc() &&
            SM.isBeforeInTranslationUnit(StarLoc, EndLoc))
        {
          SourceLocation SpellingEnd = SM.getSpellingLoc(EndLoc);
          unsigned TokenLen = Lexer::MeasureTokenLength(SpellingEnd, SM, Context->getLangOpts());
          unsigned Length = SM.getCharacterData(SpellingEnd) - SM.getCharacterData(StarLoc) +
                            TokenLen;
          if (Length > 0 && Length < 30) {
            addReplacement(Replacement(SM, StarLoc, Length, "&"));
            return;
          }
        }
        addReplacement(Replacement(SM, StarLoc, 1, "&"));
      }
    }
  }
};

static std::mutex HierarchyMutex;
static std::map<std::string, std::set<std::string>> MethodOverrides;

void addOverride(const std::string &usr1, const std::string &usr2)
{
  std::lock_guard<std::mutex> Lock(HierarchyMutex);
  MethodOverrides[usr1].insert(usr2);
  MethodOverrides[usr2].insert(usr1);
}

class HierarchyScanner : public RecursiveASTVisitor<HierarchyScanner> {
 public:
  bool VisitCXXMethodDecl(CXXMethodDecl *MD)
  {
    if (MD->isVirtual()) {
      SmallString<128> BufMD;
      if (!index::generateUSRForDecl(MD->getCanonicalDecl(), BufMD)) {
        std::string USRMD = std::string(BufMD.str());
        for (const CXXMethodDecl *Overridden : MD->overridden_methods()) {
          SmallString<128> BufBase;
          if (!index::generateUSRForDecl(Overridden->getCanonicalDecl(), BufBase)) {
            addOverride(USRMD, std::string(BufBase.str()));
          }
        }
      }
    }
    return true;
  }
};

class ConstScanner : public RecursiveASTVisitor<ConstScanner> {
 public:
  ConstScanner(ASTContext *Context) : Context(Context) {}

  bool VisitFunctionDecl(FunctionDecl *FD)
  {
    if (!FD->hasBody()) {
      return true;
    }

    const FunctionDecl *CanonicalFD = FD->getCanonicalDecl();
    SmallString<128> Buf;
    if (index::generateUSRForDecl(CanonicalFD, Buf)) {
      return true;
    }
    std::string USR = std::string(Buf.str());

    for (unsigned i = 0; i < FD->getNumParams(); ++i) {
      const ParmVarDecl *Param = FD->getParamDecl(i);
      QualType QT = Param->getType();
      if (!QT->isPointerType() && !QT->isReferenceType()) {
        continue;
      }

      if (QT->isRValueReferenceType()) {
        std::lock_guard<std::mutex> Lock(ConstUnsafeMutex);
        ConstUnsafeParams.insert({USR, i});
        continue;
      }

      ConstChecker Checker(Param, FD, Context);
      Checker.TraverseDecl(const_cast<FunctionDecl *>(FD));
      if (!Checker.IsConstSafe) {
        std::lock_guard<std::mutex> Lock(ConstUnsafeMutex);
        ConstUnsafeParams.insert({USR, i});
      }
    }

    // Also scan local variables
    struct LocalConstScanner : public RecursiveASTVisitor<LocalConstScanner> {
        ConstScanner *Parent;
        const FunctionDecl *FD;
        ASTContext *Context;
        LocalConstScanner(ConstScanner *Parent, const FunctionDecl *FD, ASTContext *Context)
            : Parent(Parent), FD(FD), Context(Context) {}

        bool VisitVarDecl(VarDecl *VD) {
            if (VD->isLocalVarDecl() && VD->hasInit()) {
                QualType QT = VD->getType();
                if ((QT->isPointerType() || QT->isReferenceType()) && !QT->getPointeeType().isConstQualified()) {
                    ConstChecker Checker(VD, FD, Context);
                    Checker.TraverseDecl(const_cast<FunctionDecl *>(FD));
                    if (!Checker.IsConstSafe) {
                        SmallString<128> Buf;
                        if (!index::generateUSRForDecl(VD, Buf)) {
                            std::lock_guard<std::mutex> Lock(ConstUnsafeMutex);
                            ConstUnsafeParams.insert({std::string(Buf.str()), LocalIndex});
                        }
                    }
                }
            }
            return true;
        }
    } LCS(this, FD, Context);
    LCS.TraverseStmt(FD->getBody());

    return true;
  }

 private:
  ASTContext *Context;
};

void propagateConstUnsafe()
{
  if (Verbose) {
    llvm::errs() << "Propagating const unsafe status through " << MethodOverrides.size()
                 << " override links...\n";
  }

  bool changed = true;
  while (changed) {
    changed = false;
    std::vector<std::pair<std::string, unsigned>> to_add;

    {
      std::lock_guard<std::mutex> Lock(ConstUnsafeMutex);
      for (const auto &pair : ConstUnsafeParams) {
        if (MethodOverrides.count(pair.first)) {
          for (const auto &related : MethodOverrides[pair.first]) {
            if (ConstUnsafeParams.find({related, pair.second}) == ConstUnsafeParams.end()) {
              to_add.push_back({related, pair.second});
            }
          }
        }
      }
    }

    if (!to_add.empty()) {
      changed = true;
      std::lock_guard<std::mutex> Lock(ConstUnsafeMutex);
      for (const auto &pair : to_add) {
        ConstUnsafeParams.insert(pair);
      }
    }
  }
}

class ScanConsumer : public ASTConsumer {
 public:
  ScanConsumer() = default;
  void HandleTranslationUnit(ASTContext &Context) override
  {
    FunctionPointerDetector FPD(&Context);
    FPD.TraverseDecl(Context.getTranslationUnitDecl());

    CallScanner CS(&Context);
    CS.TraverseDecl(Context.getTranslationUnitDecl());

    HierarchyScanner HS;
    HS.TraverseDecl(Context.getTranslationUnitDecl());

    ConstScanner ConsS(&Context);
    ConsS.TraverseDecl(Context.getTranslationUnitDecl());
  }
};

class AnalysisConsumer : public ASTConsumer {
 public:
  AnalysisConsumer(std::unique_ptr<MatchFinder> Finder, std::unique_ptr<AnalysisCallback> Callback)
      : Finder(std::move(Finder)), Callback(std::move(Callback))
  {
  }
  void HandleTranslationUnit(ASTContext &Context) override
  {
    FunctionPointerDetector FPD(&Context);
    FPD.TraverseDecl(Context.getTranslationUnitDecl());
    Finder->matchAST(Context);
  }

 private:
  std::unique_ptr<MatchFinder> Finder;
  std::unique_ptr<AnalysisCallback> Callback;
};

class RefactorConsumer : public ASTConsumer {
 public:
  RefactorConsumer()
  {
    Matcher.addMatcher(functionDecl().bind("func"), &Callback);
    Matcher.addMatcher(fieldDecl().bind("interface_decl"), &Callback);
    Matcher.addMatcher(parmVarDecl().bind("interface_decl"), &Callback);
    Matcher.addMatcher(typedefNameDecl().bind("interface_decl"), &Callback);
  }

  void HandleTranslationUnit(ASTContext &Context) override
  {
    Matcher.matchAST(Context);
  }

 private:
  RefactorCallback Callback;
  MatchFinder Matcher;
};

class MyFrontendAction : public ASTFrontendAction {
 public:
  std::unique_ptr<ASTConsumer> CreateASTConsumer(CompilerInstance & /*CI*/,
                                                 StringRef /*file*/) override
  {
    if (Mode == "scan") {
      return std::make_unique<ScanConsumer>();
    }
    if (Mode == "analyze") {
      auto Callback = std::make_unique<AnalysisCallback>();
      auto Finder = std::make_unique<MatchFinder>();
      Finder->addMatcher(functionDecl().bind("func"), Callback.get());
      return std::make_unique<AnalysisConsumer>(std::move(Finder), std::move(Callback));
    }
    return std::make_unique<RefactorConsumer>();
  }
};

int main(int argc, const char **argv)
{
  llvm::SmallString<128> CWD;
  std::error_code err = llvm::sys::fs::current_path(CWD);
  (void)err;
  InitialCWD = std::string(CWD.str());

  llvm::SmallString<128> TmpDir(InitialCWD);
  llvm::sys::path::append(TmpDir, "ref-refactor", "tmp");
  err = llvm::sys::fs::create_directories(TmpDir);

  auto ExpectedParser = CommonOptionsParser::create(argc, argv, ToolCategory);
  if (!ExpectedParser) {
    llvm::errs() << ExpectedParser.takeError();
    return 1;
  }
  CommonOptionsParser &OptionsParser = ExpectedParser.get();

  std::vector<std::string> SourcePaths = OptionsParser.getSourcePathList();
  std::vector<std::string> AllFiles;

  for (const auto &Path : SourcePaths) {
    llvm::SmallString<128> AbsPath(Path);
    err = llvm::sys::fs::make_absolute(AbsPath);

    if (llvm::sys::fs::is_directory(AbsPath)) {
      std::error_code EC;
      for (llvm::sys::fs::recursive_directory_iterator I(AbsPath, EC), E; I != E && !EC;
           I.increment(EC))
      {
        std::string File = I->path();
        std::string Ext = llvm::sys::path::extension(File).str();
        if (Ext == ".cc" || Ext == ".cpp" || Ext == ".h" || Ext == ".hh") {
          AllFiles.push_back(File);
        }
      }
    }
    else {
      AllFiles.emplace_back(AbsPath.str());
    }
  }

  std::string ErrorMessage;
  std::unique_ptr<CompilationDatabase> DB = CompilationDatabase::autoDetectFromDirectory(
      InitialCWD, ErrorMessage);

  const CompilationDatabase *Compilations = &OptionsParser.getCompilations();
  if (DB) {
    bool found_in_manual = false;
    for (const auto &File : AllFiles) {
      if (!DB->getCompileCommands(File).empty()) {
        found_in_manual = true;
        break;
      }
    }

    bool found_in_primary = false;
    for (const auto &File : AllFiles) {
      auto Cmds = Compilations->getCompileCommands(File);
      if (!Cmds.empty()) {
        // FixedCompilationDatabase returns a default command which we want to ignore
        // if we found a real one manually.
        if (Cmds[0].CommandLine.size() > 2) {
          found_in_primary = true;
          break;
        }
      }
    }

    if (found_in_manual && !found_in_primary) {
      Compilations = DB.get();
    }
  }

  loadInterfaces();
  loadIgnorePatterns();

  if (Mode == "refactor") {
    loadCandidates();
    loadConstCandidates();
    loadConstUnsafe();
  }
  else if (Mode == "analyze") {
    loadPointers();
    loadCallSafety();
    loadConstUnsafe();
  }

  for (const auto &File : AllFiles) {
    TargetFiles.insert(File);
  }

  std::string ResourceDir = getClangResourceDir();

  int Result;
  if (Jobs == 1 || AllFiles.size() <= 1) {
    ClangTool Tool(*Compilations, AllFiles);
    Tool.appendArgumentsAdjuster([](const CommandLineArguments &Args, StringRef Filename) {
      CommandLineArguments NewArgs = Args;
      if (Verbose) {
        llvm::errs() << "Adjusting args for " << Filename << ":";
        for (const auto &Arg : NewArgs) {
          llvm::errs() << " " << Arg;
        }
        llvm::errs() << "\n";
      }
      if (!NewArgs.empty()) {
        NewArgs.insert(NewArgs.begin() + 1, "-ferror-limit=0");
        NewArgs.insert(NewArgs.begin() + 1, "-Wno-unknown-warning-option");
        NewArgs.insert(NewArgs.begin() + 1, "-Wno-ignored-optimization-argument");
        NewArgs.insert(NewArgs.begin() + 1, "-w");
      }
      if (Filename.find("makesrna") != StringRef::npos) {
        if (!NewArgs.empty()) {
          NewArgs.insert(NewArgs.begin() + 1, "-DRNA_RUNTIME");
        }
      }
      return NewArgs;
    });

    if (!ResourceDir.empty()) {
      Tool.appendArgumentsAdjuster(getInsertArgumentAdjuster(
          ("-I" + ResourceDir + "/include").c_str(), ArgumentInsertPosition::BEGIN));
    }
    Result = Tool.run(newFrontendActionFactory<MyFrontendAction>().get());
    if (Result == 1) {
      Result = 0;
    }
  }
  else {
    unsigned NumThreads = (Jobs > 0) ? (unsigned)Jobs :
                                       llvm::hardware_concurrency().compute_thread_count();

    llvm::StdThreadPool Pool(llvm::hardware_concurrency(NumThreads));
    std::atomic<int> FinalResult(0);

    size_t NumFiles = AllFiles.size();
    size_t ChunkSize = std::min(size_t(8), (NumFiles + NumThreads - 1) / NumThreads);
    ChunkSize = std::max<size_t>(ChunkSize, 1);

    for (size_t i = 0; i < NumFiles; i += ChunkSize) {
      size_t End = std::min(i + ChunkSize, NumFiles);
      std::vector<std::string> Chunk(AllFiles.begin() + i, AllFiles.begin() + End);

      Pool.async([Compilations, Chunk, ResourceDir, &FinalResult]() {
        ClangTool ChunkTool(*Compilations, Chunk);
        ChunkTool.appendArgumentsAdjuster(
            [](const CommandLineArguments &Args, StringRef Filename) {
              CommandLineArguments NewArgs = Args;
              if (Verbose) {
                llvm::errs() << "Adjusting args for " << Filename << ":";
                for (const auto &Arg : NewArgs) {
                  llvm::errs() << " " << Arg;
                }
                llvm::errs() << "\n";
              }
              if (!NewArgs.empty()) {
                NewArgs.insert(NewArgs.begin() + 1, "-ferror-limit=0");
                NewArgs.insert(NewArgs.begin() + 1, "-Wno-unknown-warning-option");
                NewArgs.insert(NewArgs.begin() + 1, "-Wno-ignored-optimization-argument");
                NewArgs.insert(NewArgs.begin() + 1, "-w");
              }
              if (Filename.find("makesrna") != StringRef::npos) {
                if (!NewArgs.empty()) {
                  NewArgs.insert(NewArgs.begin() + 1, "-DRNA_RUNTIME");
                }
              }
              return NewArgs;
            });

        if (!ResourceDir.empty()) {
          ChunkTool.appendArgumentsAdjuster(getInsertArgumentAdjuster(
              ("-I" + ResourceDir + "/include").c_str(), ArgumentInsertPosition::BEGIN));
        }

        int res = ChunkTool.run(newFrontendActionFactory<MyFrontendAction>().get());
        if (res != 0 && res != 1) {
          FinalResult = res;
        }
      });
    }
    Pool.wait();
    Result = FinalResult.load();
  }

  if (Mode == "scan") {
    savePointers();
    saveCallSafety();
    propagateConstUnsafe();
    saveConstUnsafe();
  }
  else if (Mode == "analyze") {
    saveCallSafety();
    saveConstUnsafe();
  }

  if (Mode == "refactor") {
    if (Result != 0) {
      llvm::errs() << "Warning: Compilation errors occurred, but attempting to apply replacements "
                      "anyway.\n";
    }
    llvm::errs() << "Applying replacements...\n";
    for (const auto &FileRep : GlobalReplacements) {
      std::string FilePath = FileRep.first;
      llvm::errs() << "Updating " << FilePath << "\n";

      const auto &Replacements = FileRep.second;

      auto BufferOrErr = llvm::MemoryBuffer::getFile(FilePath);
      if (!BufferOrErr) {
        llvm::errs() << "Could not read file: " << FilePath << "\n";
        continue;
      }
      std::string Code = std::string(BufferOrErr.get()->getBuffer());

      auto NewCode = tooling::applyAllReplacements(Code, Replacements);
      if (!NewCode) {
        llvm::errs() << "Failed to apply replacements for " << FilePath << "\n";
        continue;
      }

      std::error_code EC;
      llvm::raw_fd_ostream OS(FilePath, EC, llvm::sys::fs::OF_Text);
      if (EC) {
        llvm::errs() << "Could not write file: " << FilePath << ": " << EC.message() << "\n";
        continue;
      }
      OS << *NewCode;
    }
  }

  return Result;
}
