/* SPDX-FileCopyrightText: 2025 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "GHOST_SystemIOS.hh"

#include "GHOST_ContextIOS.hh"
#include "GHOST_WindowIOS.hh"

#include "GHOST_Debug.hh"
#include "GHOST_EventButton.hh"
#include "GHOST_EventCursor.hh"
#include "GHOST_EventDragnDrop.hh"
#include "GHOST_EventKey.hh"
#include "GHOST_EventString.hh"
#include "GHOST_WindowManager.hh"

#ifdef WITH_INPUT_NDOF
#  include "GHOST_NDOFManagerCocoa.hh"
#endif

#import <MetalKit/MTKView.h>
#import <UIKit/UIKit.h>

#include <pthread/qos.h>
#include <sys/sysctl.h>
#include <sys/time.h>

// #define IOS_SYSTEM_LOGGING
#if defined(IOS_SYSTEM_LOGGING)
#  define IOS_SYSTEM_LOG(...) NSLog(__VA_ARGS__)
#else
#  define IOS_SYSTEM_LOG(...)
#endif

int argc = 0;
const char **argv = nullptr;

namespace blender {
struct bContext;
static bContext *C = nullptr;

/* Implemented in wm.cc. */
void WM_main_loop_body(bContext *C);

void GHOST_iOS_bindContext(bContext *CTX)
{
  C = CTX;
}
}  // namespace blender

int creator_main(int argc, const char **argv);

@interface IOSSceneDelegate : UIResponder <UIWindowSceneDelegate>

@property(strong, nonatomic) UIWindow *window;

@end

@implementation IOSSceneDelegate

- (void)scene:(UIScene *)scene
    willConnectToSession:(UISceneSession *)session
                 options:(UISceneConnectionOptions *)connectionOptions
{
  if (![scene isKindOfClass:[UIWindowScene class]]) {
    return;
  }

  creator_main(argc, argv);

  _window = [[UIWindow alloc] initWithWindowScene:(UIWindowScene *)scene];

  GHOST_SystemIOS *system = static_cast<GHOST_SystemIOS *>(GHOST_ISystem::getSystem());

  for (UIOpenURLContext *context in connectionOptions.URLContexts) {
    system->handleOpenDocumentRequest(context.URL.path);
  }
}

/* Resize every window to fill the scene, the MTKView root views follow and their
 * drawable size change sends GHOST_kEventWindowSize. */
- (void)windowScene:(UIWindowScene *)windowScene
    didUpdateCoordinateSpace:(id<UICoordinateSpace>)previousCoordinateSpace
        interfaceOrientation:(UIInterfaceOrientation)previousInterfaceOrientation
             traitCollection:(UITraitCollection *)previousTraitCollection
{
  CGRect bounds = windowScene.coordinateSpace.bounds;
  CGFloat scale = windowScene.traitCollection.displayScale;

  for (UIWindow *window in windowScene.windows) {
    if (scale > 0.0f) {
      window.rootViewController.view.contentScaleFactor = scale;
    }
    if (!CGRectEqualToRect(window.frame, bounds)) {
      window.frame = bounds;
    }
  }
}

/* Keys held while switching away may never get their key-up. */
- (void)sceneWillResignActive:(UIScene *)scene
{
  if (GHOST_SystemIOS *system = static_cast<GHOST_SystemIOS *>(GHOST_ISystem::getSystem())) {
    system->releaseHeldKeys();
  }
}

- (void)scene:(UIScene *)scene openURLContexts:(NSSet<UIOpenURLContext *> *)URLContexts
{
  GHOST_SystemIOS *system = static_cast<GHOST_SystemIOS *>(GHOST_ISystem::getSystem());

  for (UIOpenURLContext *context in URLContexts) {
    system->handleOpenDocumentRequest(context.URL.path);
  }
}

@end

@interface IOSAppDelegate : UIResponder <UIApplicationDelegate>

@end

@implementation IOSAppDelegate

- (UISceneConfiguration *)application:(UIApplication *)application
    configurationForConnectingSceneSession:(UISceneSession *)connectingSceneSession
                                   options:(UISceneConnectionOptions *)options
{
  if ([connectingSceneSession.role isEqualToString:UIWindowSceneSessionRoleApplication]) {
    UISceneConfiguration *configuration = [UISceneConfiguration
        configurationWithName:@"Default Configuration"
                  sessionRole:connectingSceneSession.role];

    configuration.delegateClass = IOSSceneDelegate.class;
    return configuration;
  }

  NSLog(@"Unsupported scene role: %@", connectingSceneSession.role);
  return nil;
}

- (BOOL)application:(UIApplication *)application
    didFinishLaunchingWithOptions:(NSDictionary *)launchOptions
{
  return YES;
}

@end

@implementation GHOST_IOSMetalRenderer
{
  id<MTLDevice> _device;
  id<MTLCommandQueue> _commandQueue;
}

- (nonnull instancetype)initWithMetalKitView:(nonnull MTKView *)mtkView
{
  self = [super init];
  if (self) {
    _device = mtkView.device;

    /* Create the command queue. */
    _commandQueue = [_device newCommandQueue];
  }

  return self;
}

- (void)drawInMTKView:(nonnull MTKView *)MTKView
{
  GHOST_SystemIOS *system = static_cast<GHOST_SystemIOS *>(GHOST_ISystem::getSystem());

  /* We should always have a window... */
  if (system->current_active_window_) {

    /* If the current window has some outstanding swaps we need to
     * service them before handing control back to Blender otherwise
     * they may go missing. */
    if (system->current_active_window_->deferred_swap_buffers_count) {
      IOS_SYSTEM_LOG(@"Issuing oustanding swaps");
      system->current_active_window_->flushDeferredSwapBuffers();
      /* Make sure we get another call to draw. */
      system->current_active_window_->needsDisplayUpdate();
      return;
    }

    system->current_active_window_->beginFrame();
  }

  /* Run the main loop to handle all events. */
  if (blender::C) {
    blender::WM_main_loop_body(blender::C);
  }

  if (system->current_active_window_) {
    system->current_active_window_->flushDeferredSwapBuffers();
    system->current_active_window_->endFrame();
  }

  /* Was there a request to switch windows? */
  if (system->next_active_window_ != nullptr) {
    if (system->current_active_window_) {
      system->current_active_window_->resignKeyWindow();
    }
    system->next_active_window_->makeKeyWindow();
    system->next_active_window_ = nullptr;
  }
}

- (void)mtkView:(nonnull MTKView *)view drawableSizeWillChange:(CGSize)size
{
  GHOST_SystemIOS *system = static_cast<GHOST_SystemIOS *>(GHOST_ISystem::getSystem());
  if (!system->current_active_window_) {
    return;
  }

  system->pushEvent(std::make_unique<GHOST_Event>(
      system->getMilliSeconds(), GHOST_kEventWindowSize, system->current_active_window_));
}

@end

int main(int argc, const char **argv)
{
  ::argc = argc;
  ::argv = argv;
  @autoreleasepool {
    return UIApplicationMain(
        argc, (char *_Nullable *)argv, nil, NSStringFromClass([IOSAppDelegate class]));
  }
}

#pragma mark KeyMap, mouse converters

static GHOST_TButton convertButton(int button)
{
  switch (button) {
    case 1 << 0:
      return GHOST_kButtonMaskLeft;
    case 1 << 1:
      return GHOST_kButtonMaskRight;
    case 1 << 2:
      return GHOST_kButtonMaskMiddle;
    case 1 << 3:
      return GHOST_kButtonMaskButton4;
    case 1 << 4:
      return GHOST_kButtonMaskButton5;
    case 1 << 5:
      return GHOST_kButtonMaskButton6;
    case 1 << 6:
      return GHOST_kButtonMaskButton7;
    default:
      return GHOST_kButtonMaskLeft;
  }
}

static GHOST_TKey convertIOSKeyToGHOST(long key_value)
{
  UIKeyboardHIDUsage key = static_cast<UIKeyboardHIDUsage>(key_value);
  switch (key) {
    /* Alphabetic keys. */
    case UIKeyboardHIDUsageKeyboardA:
      return GHOST_kKeyA;
    case UIKeyboardHIDUsageKeyboardB:
      return GHOST_kKeyB;
    case UIKeyboardHIDUsageKeyboardC:
      return GHOST_kKeyC;
    case UIKeyboardHIDUsageKeyboardD:
      return GHOST_kKeyD;
    case UIKeyboardHIDUsageKeyboardE:
      return GHOST_kKeyE;
    case UIKeyboardHIDUsageKeyboardF:
      return GHOST_kKeyF;
    case UIKeyboardHIDUsageKeyboardG:
      return GHOST_kKeyG;
    case UIKeyboardHIDUsageKeyboardH:
      return GHOST_kKeyH;
    case UIKeyboardHIDUsageKeyboardI:
      return GHOST_kKeyI;
    case UIKeyboardHIDUsageKeyboardJ:
      return GHOST_kKeyJ;
    case UIKeyboardHIDUsageKeyboardK:
      return GHOST_kKeyK;
    case UIKeyboardHIDUsageKeyboardL:
      return GHOST_kKeyL;
    case UIKeyboardHIDUsageKeyboardM:
      return GHOST_kKeyM;
    case UIKeyboardHIDUsageKeyboardN:
      return GHOST_kKeyN;
    case UIKeyboardHIDUsageKeyboardO:
      return GHOST_kKeyO;
    case UIKeyboardHIDUsageKeyboardP:
      return GHOST_kKeyP;
    case UIKeyboardHIDUsageKeyboardQ:
      return GHOST_kKeyQ;
    case UIKeyboardHIDUsageKeyboardR:
      return GHOST_kKeyR;
    case UIKeyboardHIDUsageKeyboardS:
      return GHOST_kKeyS;
    case UIKeyboardHIDUsageKeyboardT:
      return GHOST_kKeyT;
    case UIKeyboardHIDUsageKeyboardU:
      return GHOST_kKeyU;
    case UIKeyboardHIDUsageKeyboardV:
      return GHOST_kKeyV;
    case UIKeyboardHIDUsageKeyboardW:
      return GHOST_kKeyW;
    case UIKeyboardHIDUsageKeyboardX:
      return GHOST_kKeyX;
    case UIKeyboardHIDUsageKeyboardY:
      return GHOST_kKeyY;
    case UIKeyboardHIDUsageKeyboardZ:
      return GHOST_kKeyZ;

    /* Numeric keys. */
    case UIKeyboardHIDUsageKeyboard0:
      return GHOST_kKey0;
    case UIKeyboardHIDUsageKeyboard1:
      return GHOST_kKey1;
    case UIKeyboardHIDUsageKeyboard2:
      return GHOST_kKey2;
    case UIKeyboardHIDUsageKeyboard3:
      return GHOST_kKey3;
    case UIKeyboardHIDUsageKeyboard4:
      return GHOST_kKey4;
    case UIKeyboardHIDUsageKeyboard5:
      return GHOST_kKey5;
    case UIKeyboardHIDUsageKeyboard6:
      return GHOST_kKey6;
    case UIKeyboardHIDUsageKeyboard7:
      return GHOST_kKey7;
    case UIKeyboardHIDUsageKeyboard8:
      return GHOST_kKey8;
    case UIKeyboardHIDUsageKeyboard9:
      return GHOST_kKey9;

    /* Punctuation / Symbols. */
    case UIKeyboardHIDUsageKeyboardHyphen:
      return GHOST_kKeyMinus;
    case UIKeyboardHIDUsageKeyboardEqualSign:
      return GHOST_kKeyEqual;
    case UIKeyboardHIDUsageKeyboardOpenBracket:
      return GHOST_kKeyLeftBracket;
    case UIKeyboardHIDUsageKeyboardCloseBracket:
      return GHOST_kKeyRightBracket;
    case UIKeyboardHIDUsageKeyboardBackslash:
      return GHOST_kKeyBackslash;
    case UIKeyboardHIDUsageKeyboardSemicolon:
      return GHOST_kKeySemicolon;
    case UIKeyboardHIDUsageKeyboardQuote:
      return GHOST_kKeyQuote;
    case UIKeyboardHIDUsageKeyboardGraveAccentAndTilde:
      return GHOST_kKeyAccentGrave;
    case UIKeyboardHIDUsageKeyboardComma:
      return GHOST_kKeyComma;
    case UIKeyboardHIDUsageKeyboardPeriod:
      return GHOST_kKeyPeriod;
    case UIKeyboardHIDUsageKeyboardSlash:
      return GHOST_kKeySlash;

    /* Function keys */
    case UIKeyboardHIDUsageKeyboardF1:
      return GHOST_kKeyF1;
    case UIKeyboardHIDUsageKeyboardF2:
      return GHOST_kKeyF2;
    case UIKeyboardHIDUsageKeyboardF3:
      return GHOST_kKeyF3;
    case UIKeyboardHIDUsageKeyboardF4:
      return GHOST_kKeyF4;
    case UIKeyboardHIDUsageKeyboardF5:
      return GHOST_kKeyF5;
    case UIKeyboardHIDUsageKeyboardF6:
      return GHOST_kKeyF6;
    case UIKeyboardHIDUsageKeyboardF7:
      return GHOST_kKeyF7;
    case UIKeyboardHIDUsageKeyboardF8:
      return GHOST_kKeyF8;
    case UIKeyboardHIDUsageKeyboardF9:
      return GHOST_kKeyF9;
    case UIKeyboardHIDUsageKeyboardF10:
      return GHOST_kKeyF10;
    case UIKeyboardHIDUsageKeyboardF11:
      return GHOST_kKeyF11;
    case UIKeyboardHIDUsageKeyboardF12:
      return GHOST_kKeyF12;
    case UIKeyboardHIDUsageKeyboardF13:
      return GHOST_kKeyF13;
    case UIKeyboardHIDUsageKeyboardF14:
      return GHOST_kKeyF14;
    case UIKeyboardHIDUsageKeyboardF15:
      return GHOST_kKeyF15;
    case UIKeyboardHIDUsageKeyboardF16:
      return GHOST_kKeyF16;
    case UIKeyboardHIDUsageKeyboardF17:
      return GHOST_kKeyF17;
    case UIKeyboardHIDUsageKeyboardF18:
      return GHOST_kKeyF18;
    case UIKeyboardHIDUsageKeyboardF19:
      return GHOST_kKeyF19;
    case UIKeyboardHIDUsageKeyboardF20:
      return GHOST_kKeyF20;
    case UIKeyboardHIDUsageKeyboardF21:
      return GHOST_kKeyF21;
    case UIKeyboardHIDUsageKeyboardF22:
      return GHOST_kKeyF22;
    case UIKeyboardHIDUsageKeyboardF23:
      return GHOST_kKeyF23;
    case UIKeyboardHIDUsageKeyboardF24:
      return GHOST_kKeyF24;

    /* Modifier keys. */
    case UIKeyboardHIDUsageKeyboardLeftControl:
      return GHOST_kKeyLeftControl;
    case UIKeyboardHIDUsageKeyboardLeftShift:
      return GHOST_kKeyLeftShift;
    case UIKeyboardHIDUsageKeyboardLeftAlt:
      return GHOST_kKeyLeftAlt;
    case UIKeyboardHIDUsageKeyboardLeftGUI:
      return GHOST_kKeyLeftOS;
    case UIKeyboardHIDUsageKeyboardRightControl:
      return GHOST_kKeyRightControl;
    case UIKeyboardHIDUsageKeyboardRightShift:
      return GHOST_kKeyRightShift;
    case UIKeyboardHIDUsageKeyboardRightAlt:
      return GHOST_kKeyRightAlt;
    case UIKeyboardHIDUsageKeyboardRightGUI:
      return GHOST_kKeyRightOS;

    /* Arrow keys */
    case UIKeyboardHIDUsageKeyboardLeftArrow:
      return GHOST_kKeyLeftArrow;
    case UIKeyboardHIDUsageKeyboardRightArrow:
      return GHOST_kKeyRightArrow;
    case UIKeyboardHIDUsageKeyboardUpArrow:
      return GHOST_kKeyUpArrow;
    case UIKeyboardHIDUsageKeyboardDownArrow:
      return GHOST_kKeyDownArrow;

    /* Control keys. */
    case UIKeyboardHIDUsageKeyboardEscape:
      return GHOST_kKeyEsc;
    case UIKeyboardHIDUsageKeyboardSpacebar:
      return GHOST_kKeySpace;
    case UIKeyboardHIDUsageKeyboardDeleteOrBackspace:
      return GHOST_kKeyBackSpace;
    case UIKeyboardHIDUsageKeyboardTab:
      return GHOST_kKeyTab;
    case UIKeyboardHIDUsageKeyboardCapsLock:
      return GHOST_kKeyCapsLock;

    case UIKeyboardHIDUsageKeyboardReturnOrEnter:
    case UIKeyboardHIDUsageKeyboardReturn:
      return GHOST_kKeyEnter;

    case UIKeyboardHIDUsageKeyboardInsert:
      return GHOST_kKeyInsert;
    case UIKeyboardHIDUsageKeyboardDeleteForward:
      return GHOST_kKeyDelete;
    case UIKeyboardHIDUsageKeyboardPrintScreen:
      return GHOST_kKeyPrintScreen;
    case UIKeyboardHIDUsageKeyboardScrollLock:
      return GHOST_kKeyScrollLock;
    case UIKeyboardHIDUsageKeyboardPause:
      return GHOST_kKeyPause;

    case UIKeyboardHIDUsageKeyboardHome:
      return GHOST_kKeyHome;
    case UIKeyboardHIDUsageKeyboardEnd:
      return GHOST_kKeyEnd;
    case UIKeyboardHIDUsageKeyboardPageUp:
      return GHOST_kKeyUpPage;
    case UIKeyboardHIDUsageKeyboardPageDown:
      return GHOST_kKeyDownPage;

    case UIKeyboardHIDUsageKeyboardApplication:
      return GHOST_kKeyApp;
    case UIKeyboardHIDUsageKeyboardClear:
      return GHOST_kKeyClear;

    /* Numpad. */
    case UIKeyboardHIDUsageKeypad0:
      return GHOST_kKeyNumpad0;
    case UIKeyboardHIDUsageKeypad1:
      return GHOST_kKeyNumpad1;
    case UIKeyboardHIDUsageKeypad2:
      return GHOST_kKeyNumpad2;
    case UIKeyboardHIDUsageKeypad3:
      return GHOST_kKeyNumpad3;
    case UIKeyboardHIDUsageKeypad4:
      return GHOST_kKeyNumpad4;
    case UIKeyboardHIDUsageKeypad5:
      return GHOST_kKeyNumpad5;
    case UIKeyboardHIDUsageKeypad6:
      return GHOST_kKeyNumpad6;
    case UIKeyboardHIDUsageKeypad7:
      return GHOST_kKeyNumpad7;
    case UIKeyboardHIDUsageKeypad8:
      return GHOST_kKeyNumpad8;
    case UIKeyboardHIDUsageKeypad9:
      return GHOST_kKeyNumpad9;

    case UIKeyboardHIDUsageKeypadSlash:
      return GHOST_kKeyNumpadSlash;
    case UIKeyboardHIDUsageKeypadAsterisk:
      return GHOST_kKeyNumpadAsterisk;
    case UIKeyboardHIDUsageKeypadHyphen:
      return GHOST_kKeyNumpadMinus;
    case UIKeyboardHIDUsageKeypadPlus:
      return GHOST_kKeyNumpadPlus;
    case UIKeyboardHIDUsageKeypadPeriod:
      return GHOST_kKeyNumpadPeriod;

    case UIKeyboardHIDUsageKeypadNumLock:
      return GHOST_kKeyNumLock;
    case UIKeyboardHIDUsageKeypadEnter:
      return GHOST_kKeyNumpadEnter;

    /* Additional international keys. */
    case UIKeyboardHIDUsageKeyboardNonUSPound:
      /* On Apple ISO keyboard, this is the section key (§/±), no equivalent in our case. */
      return GHOST_kKeyUnknown;
    case UIKeyboardHIDUsageKeyboardNonUSBackslash:
      /* ISO backslash, bottom left of the enter key. */
      return GHOST_kKeyBackslash;
    case UIKeyboardHIDUsageKeyboardInternational1:
      /* From USB specs: Corresponds to Keyboard Non-US (/) / (?) used on Brazilian keyboards with
       *                 an additional bottom row key, located left of the shorter right-shift key.
       */
      return GHOST_kKeySlash;

    /* Unmapped / no-equivalent. */
    case UIKeyboardHIDUsageKeypadEqualSign:
    case UIKeyboardHIDUsageKeypadEqualSignAS400:
    case UIKeyboardHIDUsageKeypadComma:
    case UIKeyboardHIDUsageKeyboardPower:
    case UIKeyboardHIDUsageKeyboardExecute:
    case UIKeyboardHIDUsageKeyboardHelp:
    case UIKeyboardHIDUsageKeyboardMenu:
    case UIKeyboardHIDUsageKeyboardSelect:
    case UIKeyboardHIDUsageKeyboardStop:
    case UIKeyboardHIDUsageKeyboardAgain:
    case UIKeyboardHIDUsageKeyboardUndo:
    case UIKeyboardHIDUsageKeyboardCut:
    case UIKeyboardHIDUsageKeyboardCopy:
    case UIKeyboardHIDUsageKeyboardPaste:
    case UIKeyboardHIDUsageKeyboardFind:
    case UIKeyboardHIDUsageKeyboardMute:
    case UIKeyboardHIDUsageKeyboardVolumeUp:
    case UIKeyboardHIDUsageKeyboardVolumeDown:
    case UIKeyboardHIDUsageKeyboardLockingCapsLock:
    case UIKeyboardHIDUsageKeyboardLockingNumLock:
    case UIKeyboardHIDUsageKeyboardLockingScrollLock:
    case UIKeyboardHIDUsageKeyboardInternational2:
    case UIKeyboardHIDUsageKeyboardInternational3:
    case UIKeyboardHIDUsageKeyboardInternational4:
    case UIKeyboardHIDUsageKeyboardInternational5:
    case UIKeyboardHIDUsageKeyboardInternational6:
    case UIKeyboardHIDUsageKeyboardInternational7:
    case UIKeyboardHIDUsageKeyboardInternational8:
    case UIKeyboardHIDUsageKeyboardInternational9:
    case UIKeyboardHIDUsageKeyboardLANG1:
    case UIKeyboardHIDUsageKeyboardLANG2:
    case UIKeyboardHIDUsageKeyboardLANG3:
    case UIKeyboardHIDUsageKeyboardLANG4:
    case UIKeyboardHIDUsageKeyboardLANG5:
    case UIKeyboardHIDUsageKeyboardLANG6:
    case UIKeyboardHIDUsageKeyboardLANG7:
    case UIKeyboardHIDUsageKeyboardLANG8:
    case UIKeyboardHIDUsageKeyboardLANG9:
    case UIKeyboardHIDUsageKeyboardAlternateErase:
    case UIKeyboardHIDUsageKeyboardSysReqOrAttention:
    case UIKeyboardHIDUsageKeyboardCancel:
    case UIKeyboardHIDUsageKeyboardPrior:
    case UIKeyboardHIDUsageKeyboardSeparator:
    case UIKeyboardHIDUsageKeyboardOut:
    case UIKeyboardHIDUsageKeyboardOper:
    case UIKeyboardHIDUsageKeyboardClearOrAgain:
    case UIKeyboardHIDUsageKeyboardCrSelOrProps:
    case UIKeyboardHIDUsageKeyboardExSel:
    case UIKeyboardHIDUsageKeyboardErrorRollOver:
    case UIKeyboardHIDUsageKeyboardPOSTFail:
    case UIKeyboardHIDUsageKeyboardErrorUndefined:
    case UIKeyboardHIDUsageKeyboard_Reserved:
    default:
      return GHOST_kKeyUnknown;
  }
}

#pragma mark Utility functions

#define FIRSTFILEBUFLG 512
static bool g_hasFirstFile = false;
static char g_firstFileBuf[512];

extern "C" int GHOST_HACK_getFirstFile(char buf[FIRSTFILEBUFLG])
{
  if (g_hasFirstFile) {
    strncpy(buf, g_firstFileBuf, FIRSTFILEBUFLG - 1);
    buf[FIRSTFILEBUFLG - 1] = '\0';
    return 1;
  }
  else {
    return 0;
  }
}

#pragma mark initialization/finalization

GHOST_SystemIOS::GHOST_SystemIOS()
{
  int mib[2];
  struct timeval boottime;
  size_t len;

  modifier_mask_ = 0;
  outside_loop_event_processed_ = false;
  need_delayed_application_become_active_event_processing_ = false;

  /* TODO: sysctl likely should be replaced with another approach. */
  mib[0] = CTL_KERN;
  mib[1] = KERN_BOOTTIME;
  len = sizeof(struct timeval);

  sysctl(mib, 2, &boottime, &len, NULL, 0);
  m_start_time = ((boottime.tv_sec * 1000) + (boottime.tv_usec / 1000));

  ignore_window_sized_message_ = false;
  ignore_momentum_scroll_ = false;
  multi_touch_scroll_ = false;
  last_warp_timestamp_ = 0;
}

GHOST_SystemIOS::~GHOST_SystemIOS()
{
  stopKeyRepeat();
}

GHOST_TSuccess GHOST_SystemIOS::init()
{
  GHOST_TSuccess success = GHOST_System::init();
  if (success) {
#ifdef WITH_INPUT_NDOF
    m_ndofManager = new GHOST_NDOFManagerCocoa(*this);
#endif
    resolvePersistedFolderBookmarks();
  }
  return success;
}

#pragma mark window management

uint64_t GHOST_SystemIOS::getMilliSeconds() const
{
  struct timeval currentTime;

  gettimeofday(&currentTime, NULL);
  return ((currentTime.tv_sec * 1000) + (currentTime.tv_usec / 1000) - m_start_time);
}

uint8_t GHOST_SystemIOS::getNumDisplays() const
{
  return 1;
}

void GHOST_SystemIOS::getMainDisplayDimensions(uint32_t &width, uint32_t &height) const
{
  CGRect screenRect = [[UIScreen mainScreen] bounds];
  CGFloat scaling_fac = [UIScreen mainScreen].scale;
  CGFloat screenWidth = screenRect.size.width * scaling_fac;
  CGFloat screenHeight = screenRect.size.height * scaling_fac;

  if (screenWidth <= 0 || screenHeight <= 0) {
    GHOST_ASSERT(false, "Negative or null display dimmensions");
    screenWidth = 2532;
    screenHeight = 1170;
  }

  width = screenWidth;
  height = screenHeight;
}

void GHOST_SystemIOS::getAllDisplayDimensions(uint32_t &width, uint32_t &height) const
{
  /* TOOD: iOS passthrough. */
  getMainDisplayDimensions(width, height);
}

GHOST_IWindow *GHOST_SystemIOS::createWindow(const char *title,
                                             int32_t /*left*/,
                                             int32_t /*top*/,
                                             uint32_t /*width*/,
                                             uint32_t /*height*/,
                                             GHOST_TWindowState state,
                                             GHOST_GPUSettings gpu_settings,
                                             const bool /*exclusive*/,
                                             const bool is_dialog,
                                             const GHOST_IWindow *parent_window)
{
  const GHOST_ContextParams context_params = GHOST_CONTEXT_PARAMS_FROM_GPU_SETTINGS(gpu_settings);
  GHOST_IWindow *window = nullptr;
  @autoreleasepool {

    /* Create window at the scene size, which is smaller than the screen when windowed. */
    UIWindowScene *scene =
        (UIWindowScene *)[UIApplication sharedApplication].connectedScenes.anyObject;
    CGRect bounds = scene ? scene.coordinateSpace.bounds : [[UIScreen mainScreen] bounds];

    window = (GHOST_IWindow *)new GHOST_WindowIOS(this,
                                                  title,
                                                  (int)bounds.origin.x,
                                                  (int)bounds.origin.y,
                                                  (unsigned int)bounds.size.width,
                                                  (unsigned int)bounds.size.height,
                                                  state,
                                                  gpu_settings.context_type,
                                                  context_params,
                                                  is_dialog,
                                                  (GHOST_WindowIOS *)parent_window);

    if (window->getValid()) {
      // Store the pointer to the window
      GHOST_ASSERT(window_manager_, "m_windowManager not initialized");
      window_manager_->addWindow(window);
      window_manager_->setActiveWindow(window);
      pushEvent(
          std::make_unique<GHOST_Event>(getMilliSeconds(), GHOST_kEventWindowActivate, window));
      pushEvent(std::make_unique<GHOST_Event>(getMilliSeconds(), GHOST_kEventWindowSize, window));
    }
    else {
      GHOST_PRINT("GHOST_SystemIOS::createWindow(): window invalid\n");
      delete window;
      window = nullptr;
    }
  }
  return window;
}

/**
 * Create a new offscreen context.
 * Never explicitly delete the context, use #disposeContext() instead.
 * \return The new context (or 0 if creation failed).
 */
GHOST_IContext *GHOST_SystemIOS::createOffscreenContext(GHOST_GPUSettings gpu_settings)
{
  const GHOST_ContextParams context_params_offscreen =
      GHOST_CONTEXT_PARAMS_FROM_GPU_SETTINGS_OFFSCREEN(gpu_settings);

  GHOST_Context *context = new GHOST_ContextIOS(context_params_offscreen, nullptr, nullptr);
  if (context->initializeDrawingContext()) {
    return context;
  }

  delete context;
  return nullptr;
}

/**
 * Dispose of a context.
 * \param context: Pointer to the context to be disposed.
 * \return Indication of success.
 */
GHOST_TSuccess GHOST_SystemIOS::disposeContext(GHOST_IContext *context)
{
  delete context;

  return GHOST_kSuccess;
}

/**
 * \note : returns 0,0 on ios as no cursor is present.
 * TODO: If external mouse or trackpad is connected, we can query cursor position.
 */
GHOST_TSuccess GHOST_SystemIOS::getCursorPosition(int32_t & /*x*/, int32_t & /*y*/) const
{
  /* iOS Passthrough. */
  GHOST_IWindow *window = this->window_manager_->getActiveWindow();
  if (!window) {
    return GHOST_kFailure;
  }
  // GHOST_ASSERT(FALSE,"GHOST_SystemIOS::getCursorPosition unsupported on iOS");
  return GHOST_kSuccess;
}

/**
 * \note : expect Cocoa screen coordinates
 * TODO: If external mouse or trackpad is connected, we can set cursor position.
 */
GHOST_TSuccess GHOST_SystemIOS::setCursorPosition(int32_t x, int32_t y)
{
  GHOST_WindowIOS *window = (GHOST_WindowIOS *)window_manager_->getActiveWindow();
  if (!window)
    return GHOST_kFailure;

  pushEvent(std::make_unique<GHOST_EventCursor>(
      getMilliSeconds(), GHOST_kEventCursorMove, window, x, y, window->getTabletData()));
  outside_loop_event_processed_ = true;

  return GHOST_kSuccess;
}

GHOST_TSuccess GHOST_SystemIOS::setMouseCursorPosition(int32_t /*x*/, int32_t /*y*/)
{
  /* iOS Passthrough. */
  GHOST_WindowIOS *window = (GHOST_WindowIOS *)window_manager_->getActiveWindow();
  if (!window)
    return GHOST_kFailure;
  GHOST_ASSERT(FALSE, "GHOST_SystemIOS::setMouseCursorPosition unsupported on iOS");
  return GHOST_kSuccess;
}

GHOST_TSuccess GHOST_SystemIOS::getModifierKeys(GHOST_ModifierKeys &keys) const
{
  keys.set(GHOST_kModifierKeyLeftOS, (modifier_mask_ & UIKeyModifierCommand) != 0);
  keys.set(GHOST_kModifierKeyLeftAlt, (modifier_mask_ & UIKeyModifierAlternate) != 0);
  keys.set(GHOST_kModifierKeyLeftShift, (modifier_mask_ & UIKeyModifierShift) != 0);
  keys.set(GHOST_kModifierKeyLeftControl, (modifier_mask_ & UIKeyModifierControl) != 0);

  return GHOST_kSuccess;
}

GHOST_TSuccess GHOST_SystemIOS::getButtons(GHOST_Buttons & /*buttons*/) const
{
  /* iOS Passthrough. */
  return GHOST_kSuccess;
}
GHOST_TCapabilityFlag GHOST_SystemIOS::getCapabilities() const
{
  /* NOTE: #GHOST_kCapabilityMultipleWindows isn't supported, a window covers the whole screen and
   * there is no way to switch back to the window below it.
   *
   * NOTE: #GHOST_kCapabilityInputIME is only for the caret position #beginIME receives, which is
   * kept above the on-screen keyboard. There is no IME composition.
   *
   * NOTE: #GHOST_kCapabilityWindowDecorationStyles only colors the window behind the view, which
   * shows while the view slides up above the on-screen keyboard. */
  return GHOST_TCapabilityFlag(GHOST_kCapabilityGPUReadFrontBuffer | GHOST_kCapabilityInputIME |
                               GHOST_kCapabilityWindowDecorationStyles);
}

#pragma mark Event handlers

/**
 * The event queue polling function
 */
bool GHOST_SystemIOS::processEvents(bool /*waitForEvent*/)
{
  /*
   Touch screen events are being processed through the UIView interactions
   We may need some additional code here to handle key presses if an external keybaord
   is attached
   */
  return true;
}

GHOST_TSuccess GHOST_SystemIOS::handleApplicationBecomeActiveEvent()
{
  modifier_mask_ = 0;

  outside_loop_event_processed_ = true;
  return GHOST_kSuccess;
}

bool GHOST_SystemIOS::hasDialogWindow()
{
  for (GHOST_IWindow *iwindow : window_manager_->getWindows()) {
    GHOST_WindowIOS *window = (GHOST_WindowIOS *)iwindow;
    if (window->isDialog()) {
      return true;
    }
  }
  return false;
}

void GHOST_SystemIOS::notifyExternalEventProcessed()
{
  outside_loop_event_processed_ = true;
}

GHOST_TSuccess GHOST_SystemIOS::handleWindowEvent(GHOST_TEventType eventType,
                                                  GHOST_WindowIOS *window)
{
  if (!validWindow(window)) {
    return GHOST_kFailure;
  }
  switch (eventType) {
    case GHOST_kEventWindowClose:
      pushEvent(std::make_unique<GHOST_Event>(getMilliSeconds(), GHOST_kEventWindowClose, window));
      break;
    case GHOST_kEventWindowActivate:
      window_manager_->setActiveWindow(window);
      window->loadCursor(window->getCursorVisibility(), window->getCursorShape());
      pushEvent(
          std::make_unique<GHOST_Event>(getMilliSeconds(), GHOST_kEventWindowActivate, window));
      break;
    case GHOST_kEventWindowDeactivate:
      window_manager_->setWindowInactive(window);
      pushEvent(
          std::make_unique<GHOST_Event>(getMilliSeconds(), GHOST_kEventWindowDeactivate, window));
      break;
    case GHOST_kEventWindowUpdate:
      if (native_pixel_) {
        window->setNativePixelSize();
        pushEvent(std::make_unique<GHOST_Event>(
            getMilliSeconds(), GHOST_kEventNativeResolutionChange, window));
      }
      pushEvent(
          std::make_unique<GHOST_Event>(getMilliSeconds(), GHOST_kEventWindowUpdate, window));
      break;
    case GHOST_kEventWindowMove:
      pushEvent(std::make_unique<GHOST_Event>(getMilliSeconds(), GHOST_kEventWindowMove, window));
      break;
    case GHOST_kEventWindowSize:
      if (!ignore_window_sized_message_) {
        // Enforce only one resize message per event loop
        // (coalescing all the live resize messages)
        window->updateDrawingContext();
        pushEvent(
            std::make_unique<GHOST_Event>(getMilliSeconds(), GHOST_kEventWindowSize, window));
        // Mouse up event is trapped by the resizing event loop,
        // so send it anyway to the window manager.
        pushEvent(std::make_unique<GHOST_EventButton>(getMilliSeconds(),
                                                      GHOST_kEventButtonUp,
                                                      window,
                                                      GHOST_kButtonMaskLeft,
                                                      GHOST_TABLET_DATA_NONE));
      }
      break;
    case GHOST_kEventNativeResolutionChange:
      if (native_pixel_) {
        pushEvent(std::make_unique<GHOST_Event>(
            getMilliSeconds(), GHOST_kEventNativeResolutionChange, window));
      }

    default:
      return GHOST_kFailure;
      break;
  }

  outside_loop_event_processed_ = true;

  return GHOST_kSuccess;
}

GHOST_TSuccess GHOST_SystemIOS::popupOnScreenKeyboard(
    GHOST_IWindow *window, const GHOST_KeyboardProperties &keyboard_properties)
{
  if (!validWindow((GHOST_IWindow *)window)) {
    return GHOST_kFailure;
  }
  GHOST_WindowIOS *windowIOS = (GHOST_WindowIOS *)window;
  return windowIOS->popupOnScreenKeyboard(keyboard_properties);
}

GHOST_TSuccess GHOST_SystemIOS::hideOnScreenKeyboard(GHOST_IWindow *window)
{
  if (!validWindow((GHOST_IWindow *)window)) {
    return GHOST_kFailure;
  }

  GHOST_WindowIOS *windowIOS = (GHOST_WindowIOS *)window;

  return windowIOS->hideOnScreenKeyboard();
}

GHOST_TSuccess GHOST_SystemIOS::setOnScreenKeyInput(GHOST_IWindow *window,
                                                    bool active,
                                                    int32_t x,
                                                    int32_t y)
{
  if (!validWindow((GHOST_IWindow *)window)) {
    return GHOST_kFailure;
  }

  GHOST_WindowIOS *windowIOS = (GHOST_WindowIOS *)window;

  return windowIOS->setOnScreenKeyInput(active, x, y);
}

GHOST_TSuccess GHOST_SystemIOS::startSecurityScopedFileAccess(const char *filepath)
{
  NSURL *url = [NSURL fileURLWithPath:[NSString stringWithUTF8String:filepath]];
  BOOL success = [url startAccessingSecurityScopedResource];

  return success ? GHOST_kSuccess : GHOST_kFailure;
}

GHOST_TSuccess GHOST_SystemIOS::stopSecurityScopedFileAccess(const char *filepath)
{
  NSURL *url = [NSURL fileURLWithPath:[NSString stringWithUTF8String:filepath]];
  [url stopAccessingSecurityScopedResource];

  return GHOST_kSuccess;
}

#define FOLDER_BOOKMARKS_DEFAULTS_KEY "BlenderFolderBookmarks"

GHOST_TSuccess GHOST_SystemIOS::presentFolderPicker(GHOST_IWindow *window)
{
  GHOST_WindowIOS *window_ios = static_cast<GHOST_WindowIOS *>(window);
  window_ios->presentFolderPicker();
  return GHOST_kSuccess;
}

GHOST_TSuccess GHOST_SystemIOS::saveFolderBookmark(void *folderURL, const char *identifier)
{
  NSURL *url = (NSURL *)folderURL;
  NSString *key = [NSString stringWithUTF8String:identifier];

  NSError *error = nil;
  NSData *bookmark = [url bookmarkDataWithOptions:0
                   includingResourceValuesForKeys:nil
                                    relativeToURL:nil
                                            error:&error];
  if (!bookmark) {
    NSLog(@"GHOST_SystemIOS::saveFolderBookmark: bookmark creation failed: %@", error);
    return GHOST_kFailure;
  }

  NSString *defaults_key = @FOLDER_BOOKMARKS_DEFAULTS_KEY;
  NSMutableDictionary *stored =
      [[[NSUserDefaults standardUserDefaults] dictionaryForKey:defaults_key] mutableCopy] ?:
          [NSMutableDictionary dictionary];
  stored[key] = bookmark;
  [[NSUserDefaults standardUserDefaults] setObject:stored forKey:defaults_key];

  pushEvent(
      std::make_unique<GHOST_EventString>(getMilliSeconds(),
                                          GHOST_kEventFolderBookmarkAdded,
                                          current_active_window_,
                                          static_cast<GHOST_TEventDataPtr>(strdup(identifier))));

  return GHOST_kSuccess;
}

GHOST_TSuccess GHOST_SystemIOS::removeFolderBookmark(const char *folderpath)
{
  NSString *key = [NSString stringWithUTF8String:folderpath];
  NSString *defaults_key = @FOLDER_BOOKMARKS_DEFAULTS_KEY;

  NSDictionary<NSString *, NSData *> *stored = [[NSUserDefaults standardUserDefaults]
      dictionaryForKey:defaults_key];
  NSData *bookmark = stored[key];
  if (!bookmark) {
    /* Not a granted folder bookmark - nothing to do. */
    return GHOST_kSuccess;
  }

  BOOL stale = NO;
  NSError *error = nil;
  NSURL *url = [NSURL URLByResolvingBookmarkData:bookmark
                                         options:0
                                   relativeToURL:nil
                             bookmarkDataIsStale:&stale
                                           error:&error];
  if (url) {
    [url stopAccessingSecurityScopedResource];
  }

  NSMutableDictionary *mutable_stored = [stored mutableCopy];
  [mutable_stored removeObjectForKey:key];
  [[NSUserDefaults standardUserDefaults] setObject:mutable_stored forKey:defaults_key];

  return GHOST_kSuccess;
}

GHOST_TSuccess GHOST_SystemIOS::resolvePersistedFolderBookmarks()
{
  NSString *defaults_key = @FOLDER_BOOKMARKS_DEFAULTS_KEY;
  NSDictionary<NSString *, NSData *> *stored = [[NSUserDefaults standardUserDefaults]
      dictionaryForKey:defaults_key];

  for (NSString *key in stored) {
    BOOL stale = NO;
    NSError *error = nil;
    NSURL *url = [NSURL URLByResolvingBookmarkData:stored[key]
                                           options:0
                                     relativeToURL:nil
                               bookmarkDataIsStale:&stale
                                             error:&error];
    if (!url) {
      NSLog(@"GHOST_SystemIOS::resolvePersistedFolderBookmarks: resolve failed for %@: %@",
            key,
            error);
      continue;
    }
    if (![url startAccessingSecurityScopedResource]) {
      NSLog(@"GHOST_SystemIOS::resolvePersistedFolderBookmarks: failed to start scope for %@",
            key);
    }
  }

  return GHOST_kSuccess;
}

// Note: called from NSWindow subclass
GHOST_TSuccess GHOST_SystemIOS::handleDraggingEvent(GHOST_TEventType eventType,
                                                    GHOST_TDragnDropTypes draggedObjectType,
                                                    GHOST_WindowIOS *window,
                                                    int mouseX,
                                                    int mouseY,
                                                    void *data)
{
  if (!validWindow((GHOST_IWindow *)window)) {
    return GHOST_kFailure;
  }
  switch (eventType) {
    case GHOST_kEventDraggingEntered:
    case GHOST_kEventDraggingUpdated:
    case GHOST_kEventDraggingExited:
      window->clientToScreenIntern(mouseX, mouseY, mouseX, mouseY);
      pushEvent(std::make_unique<GHOST_EventDragnDrop>(
          getMilliSeconds(), eventType, draggedObjectType, window, mouseX, mouseY, nullptr));
      break;

    case GHOST_kEventDraggingDropDone: {
      uint8_t *temp_buff;
      GHOST_TStringArray *strArray;
      NSArray *droppedArray;
      size_t pastedTextSize;
      NSString *droppedStr;
      GHOST_TDragnDropDataPtr eventData;
      int i;

      if (!data)
        return GHOST_kFailure;

      switch (draggedObjectType) {
        case GHOST_kDragnDropTypeFilenames:
          droppedArray = (NSArray *)data;

          strArray = (GHOST_TStringArray *)malloc(sizeof(GHOST_TStringArray));
          if (!strArray)
            return GHOST_kFailure;

          strArray->count = [droppedArray count];
          if (strArray->count == 0) {
            free(strArray);
            return GHOST_kFailure;
          }

          strArray->strings = (uint8_t **)malloc(strArray->count * sizeof(uint8_t *));

          for (i = 0; i < strArray->count; i++) {
            droppedStr = [droppedArray objectAtIndex:i];

            pastedTextSize = [droppedStr lengthOfBytesUsingEncoding:NSUTF8StringEncoding];
            temp_buff = (uint8_t *)malloc(pastedTextSize + 1);

            if (!temp_buff) {
              strArray->count = i;
              break;
            }

            strncpy((char *)temp_buff,
                    [droppedStr cStringUsingEncoding:NSUTF8StringEncoding],
                    pastedTextSize);
            temp_buff[pastedTextSize] = '\0';

            strArray->strings[i] = temp_buff;
          }

          eventData = static_cast<GHOST_TDragnDropDataPtr>(strArray);
          break;

        case GHOST_kDragnDropTypeString:
          droppedStr = (NSString *)data;
          pastedTextSize = [droppedStr lengthOfBytesUsingEncoding:NSUTF8StringEncoding];

          temp_buff = (uint8_t *)malloc(pastedTextSize + 1);

          if (temp_buff == NULL) {
            return GHOST_kFailure;
          }

          strncpy((char *)temp_buff,
                  [droppedStr cStringUsingEncoding:NSUTF8StringEncoding],
                  pastedTextSize);

          temp_buff[pastedTextSize] = '\0';

          eventData = static_cast<GHOST_TDragnDropDataPtr>(temp_buff);
          break;

        case GHOST_kDragnDropTypeBitmap: {
          /* Unsupported iOS. */
          return GHOST_kFailure;
          break;
        }
        default:
          return GHOST_kFailure;
          break;
      }

      pushEvent(std::make_unique<GHOST_EventDragnDrop>(
          getMilliSeconds(), eventType, draggedObjectType, window, mouseX, mouseY, eventData));

      break;
    }
    default:
      return GHOST_kFailure;
  }
  outside_loop_event_processed_ = true;
  return GHOST_kSuccess;
}

void GHOST_SystemIOS::handleQuitRequest()
{
  GHOST_Window *window = (GHOST_Window *)window_manager_->getActiveWindow();

  // Discard quit event if we are in cursor grab sequence
  if (window && window->getCursorGrabModeIsWarp())
    return;

  // Push the event to Blender so it can open a dialog if needed
  pushEvent(std::make_unique<GHOST_Event>(getMilliSeconds(), GHOST_kEventQuitRequest, window));
  outside_loop_event_processed_ = true;
}

bool GHOST_SystemIOS::handleOpenDocumentRequest(void *filepathStr)
{
  NSString *filepath = (NSString *)filepathStr;

  @autoreleasepool {
    if (!current_active_window_) {
      return NO;
    }

    /* Discard event if we are in cursor grab sequence,
     * it'll lead to "stuck cursor" situation if the alert panel is raised. */
    if (current_active_window_->getCursorGrabModeIsWarp()) {
      return NO;
    }

    const size_t filenameTextSize = [filepath lengthOfBytesUsingEncoding:NSUTF8StringEncoding];
    char *temp_buff = (char *)malloc(filenameTextSize + 1);

    if (temp_buff == nullptr) {
      return GHOST_kFailure;
    }

    memcpy(temp_buff, [filepath cStringUsingEncoding:NSUTF8StringEncoding], filenameTextSize);
    temp_buff[filenameTextSize] = '\0';

    pushEvent(std::make_unique<GHOST_EventString>(getMilliSeconds(),
                                                  GHOST_kEventOpenMainFile,
                                                  current_active_window_,
                                                  static_cast<GHOST_TEventDataPtr>(temp_buff)));
  }
  return YES;
}

/* None of this currently required for iOS */
#if 0
GHOST_TSuccess GHOST_SystemIOS::handleTabletEvent(void * /*eventPtr*/, short /*eventType*/)
{
  GHOST_WindowIOS *window = (GHOST_WindowIOS *)window_manager_->getActiveWindow();
  if (!window)
    return GHOST_kFailure;

  return GHOST_kSuccess;
}

bool GHOST_SystemIOS::handleTabletEvent(void * /*eventPtr*/)
{
  /* TODO: Handle events. */
  GHOST_ASSERT(FALSE,"GHOST_SystemIOS::handleTabletEvent unsupported on iOS");
  return true;
}

#  include <Metal/Metal.h>
bool frame_capture = false;
extern id<MTLDevice> extern_device;
#endif

GHOST_TSuccess GHOST_SystemIOS::handleMouseEvent(void *eventPtr)
{
  GHOST_IOSMouseEventData *data = static_cast<GHOST_IOSMouseEventData *>(eventPtr);
  const GHOST_TButton buttonKey = convertButton(data->buttonMask);

  CGPoint location = [data->touch locationInView:current_active_window_->getView()];
  CGPoint scaledLocation = current_active_window_->scalePointToWindow(location);

  switch (data->touch.phase) {
    case UITouchPhaseBegan: {
      pushEvent(std::make_unique<GHOST_EventButton>(getMilliSeconds(),
                                                    GHOST_kEventButtonDown,
                                                    current_active_window_,
                                                    buttonKey,
                                                    GHOST_TABLET_DATA_NONE));
      break;
    }
    case UITouchPhaseMoved:
    case UITouchPhaseStationary: {
      pushEvent(std::make_unique<GHOST_EventCursor>(getMilliSeconds(),
                                                    GHOST_kEventCursorMove,
                                                    current_active_window_,
                                                    scaledLocation.x,
                                                    scaledLocation.y,
                                                    GHOST_TABLET_DATA_NONE));
      break;
    }
    case UITouchPhaseEnded:
    case UITouchPhaseCancelled: {
      pushEvent(std::make_unique<GHOST_EventButton>(getMilliSeconds(),
                                                    GHOST_kEventButtonUp,
                                                    current_active_window_,
                                                    buttonKey,
                                                    GHOST_TABLET_DATA_NONE));
      break;
    }
    default:
      break;
  }

  return GHOST_kSuccess;
}

/* iOS doesn't expose the user's key repeat settings. */
static constexpr NSTimeInterval key_repeat_delay = 0.5;
static constexpr NSTimeInterval key_repeat_interval = 1.0 / 30.0;

void GHOST_SystemIOS::startKeyRepeat(GHOST_TKey key, const char *utf8_buf)
{
  stopKeyRepeat();
  key_repeat_key_ = key;
  memcpy(key_repeat_utf8_, utf8_buf, sizeof(key_repeat_utf8_));

  NSTimer *timer = [NSTimer
      timerWithTimeInterval:key_repeat_interval
                    repeats:YES
                      block:^(NSTimer * /*timer*/) {
                        if (current_active_window_) {
                          pushEvent(std::make_unique<GHOST_EventKey>(getMilliSeconds(),
                                                                     GHOST_kEventKeyDown,
                                                                     current_active_window_,
                                                                     key_repeat_key_,
                                                                     true,
                                                                     key_repeat_utf8_));
                        }
                      }];
  timer.fireDate = [NSDate dateWithTimeIntervalSinceNow:key_repeat_delay];
  /* Common modes so that it also fires while UIKit tracks a touch. */
  [NSRunLoop.mainRunLoop addTimer:timer forMode:NSRunLoopCommonModes];
  key_repeat_timer_ = timer;
}

void GHOST_SystemIOS::stopKeyRepeat()
{
  /* The run loop releases the timer once invalidated. */
  [(NSTimer *)key_repeat_timer_ invalidate];
  key_repeat_timer_ = nullptr;
  key_repeat_key_ = GHOST_kKeyUnknown;
}

void GHOST_SystemIOS::releaseHeldKeys()
{
  if (current_active_window_) {
    auto push_key_up = [&](GHOST_TKey key) {
      pushEvent(std::make_unique<GHOST_EventKey>(
          getMilliSeconds(), GHOST_kEventKeyUp, current_active_window_, key, false, nullptr));
    };
    if (key_repeat_key_ != GHOST_kKeyUnknown) {
      push_key_up(key_repeat_key_);
    }
    const std::pair<UIKeyModifierFlags, GHOST_TKey> modifiers[] = {
        {UIKeyModifierShift, GHOST_kKeyLeftShift},
        {UIKeyModifierControl, GHOST_kKeyLeftControl},
        {UIKeyModifierAlternate, GHOST_kKeyLeftAlt},
        {UIKeyModifierCommand, GHOST_kKeyLeftOS},
    };
    for (const auto &[flag, key] : modifiers) {
      if (modifier_mask_ & flag) {
        push_key_up(key);
      }
    }
  }
  stopKeyRepeat();
  modifier_mask_ = 0;
}

GHOST_TSuccess GHOST_SystemIOS::handleKeyEvent(void *eventPtr)
{
  UIPress *press = static_cast<UIPress *>(eventPtr);

  /* Update modifier mask. */
  modifier_mask_ = press.key.modifierFlags;

  /* Parse key and UTF-8 character, similar logic as Cocoa. */
  const GHOST_TKey key_code = convertIOSKeyToGHOST(press.key.keyCode);

  char utf8_buf[128] = {"\0"};
  NSString *key_characters = press.key.characters;
  if (key_characters.length > 0) {
    strcpy(utf8_buf, key_characters.UTF8String);
  }

  /* Arrow keys should not have UTF-8. */
  if ((key_code >= GHOST_kKeyLeftArrow) && (key_code <= GHOST_kKeyDownArrow)) {
    utf8_buf[0] = '\0';
  }

  /* F-keys should not have UTF-8. */
  if ((key_code >= GHOST_kKeyF1) && (key_code <= GHOST_kKeyF20)) {
    utf8_buf[0] = '\0';
  }

  /* No text with command key pressed. */
  if (key_code == GHOST_kKeyLeftOS || key_code == GHOST_kKeyRightOS) {
    utf8_buf[0] = '\0';
  }

  if (key_code == GHOST_kKeyUnknown) {
    return GHOST_kFailure;
  }

  switch (press.phase) {
    case UIPressPhaseBegan:
      /* Key Down. */
      pushEvent(std::make_unique<GHOST_EventKey>(getMilliSeconds(),
                                                 GHOST_kEventKeyDown,
                                                 current_active_window_,
                                                 key_code,
                                                 false,
                                                 utf8_buf));
      if (!GHOST_KEY_MODIFIER_CHECK(key_code) && key_code != GHOST_kKeyCapsLock) {
        startKeyRepeat(key_code, utf8_buf);
      }
      return GHOST_kSuccess;
    case UIPressPhaseEnded:
    case UIPressPhaseCancelled:
      /* Key Up. */
      if (key_code == key_repeat_key_) {
        stopKeyRepeat();
      }
      pushEvent(std::make_unique<GHOST_EventKey>(
          getMilliSeconds(), GHOST_kEventKeyUp, current_active_window_, key_code, false, nullptr));
      return GHOST_kSuccess;
    case UIPressPhaseStationary:
      /* Still held, repeats come from #startKeyRepeat. */
    case UIPressPhaseChanged:
      /* Analog button phase, currently unhandled. */
    default:
      return GHOST_kFailure;
  }
}

#pragma mark Clipboard get/set

char *GHOST_SystemIOS::getClipboard(bool /*selection*/) const
{
  @autoreleasepool {
    UIPasteboard *pasteBoard = [UIPasteboard generalPasteboard];
    NSString *textPasted = pasteBoard.string;

    if (textPasted == nil) {
      return nullptr;
    }

    const size_t pastedTextSize = [textPasted lengthOfBytesUsingEncoding:NSUTF8StringEncoding];

    char *temp_buff = (char *)malloc(pastedTextSize + 1);

    if (temp_buff == nullptr) {
      return nullptr;
    }

    memcpy(temp_buff, [textPasted cStringUsingEncoding:NSUTF8StringEncoding], pastedTextSize);
    temp_buff[pastedTextSize] = '\0';
    return temp_buff;
  }
  return nullptr;
}

void GHOST_SystemIOS::putClipboard(const char *buffer, bool selection) const
{
  if (selection) {
    return; /* For copying the selection, used on X11. */
  }

  @autoreleasepool {
    UIPasteboard *pasteBoard = UIPasteboard.generalPasteboard;
    NSString *textToCopy = [NSString stringWithCString:buffer encoding:NSUTF8StringEncoding];
    [pasteBoard setString:textToCopy];
  }
}

GHOST_IWindow *GHOST_SystemIOS::getWindowUnderCursor(int32_t /*x*/, int32_t /*y*/)
{
  GHOST_ASSERT(FALSE, "GHOST_SystemIOS::getWindowUnderCursor unsupported on iOS");
  return nullptr;
}
