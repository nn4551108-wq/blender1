/* SPDX-FileCopyrightText: 2025 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "GHOST_WindowIOS.hh"

#include "GHOST_ContextIOS.hh"
#include "GHOST_ISystem.hh"
#include "GHOST_SystemIOS.hh"

#include "GHOST_Debug.hh"
#include "GHOST_EventButton.hh"
#include "GHOST_EventCursor.hh"
#include "GHOST_EventDragnDrop.hh"
#include "GHOST_EventKey.hh"
#include "GHOST_EventTouch.hh"
#include "GHOST_EventTrackpad.hh"
#include "GHOST_EventWheel.hh"

#import <GameController/GameController.h>
#import <Metal/Metal.h>
#import <QuartzCore/QuartzCore.h>
#import <UIKit/UIKit.h>
#import <UIKit/UIPencilInteraction.h>
#import <UniformTypeIdentifiers/UniformTypeIdentifiers.h>

#include <optional>
#include <string>
#include <unordered_map>

// #define IOS_INPUT_LOGGING
#if defined(IOS_INPUT_LOGGING)
#  define IOS_INPUT_LOG(...) NSLog(__VA_ARGS__)
#else
#  define IOS_INPUT_LOG(...)
#endif

// #define IOS_WINDOW_LOGGING
#if defined(IOS_WINDOW_LOGGING)
#  define IOS_WINDOW_LOG(...) NSLog(__VA_ARGS__)
#else
#  define IOS_WINDOW_LOG(...)
#endif

struct TouchData {
  CGPoint pos;
  bool part_of_multitouch = false;
};

struct UserInputEvent {
  enum EventTypes {
    CURSOR_MOVE,
    PAN_GESTURE,
    PAN_GESTURE_TWO_FINGERS,
    PINCH_GESTURE,
    WHEEL,
    LEFT_BUTTON_DOWN,
    LEFT_BUTTON_UP,
    PENCIL_TAP,
  };
  EventTypes event_list[10];
  int num_events;
  CGPoint location;
  CGPoint translation;
  CGFloat distance;
  bool pencil_used;

  UserInputEvent(CGPoint *loc, CGPoint *tran, CGFloat *dist, bool pencil)
  {
    num_events = 0;
    location = loc ? *loc : CGPointMake(-1.0f, -1.0f);
    translation = tran ? *tran : CGPointMake(0.0f, 0.0f);
    distance = dist ? *dist : 0.0f;
    pencil_used = pencil;
  }

  void add_event(EventTypes event_type)
  {
    GHOST_ASSERT(num_events <= sizeof(event_list) / sizeof(*event_list),
                 "add_event: Failed to add event");
    event_list[num_events] = event_type;
    num_events++;
  }

  NSString *getEventTypeDesc(EventTypes event_type) const
  {
    switch (event_type) {
      case CURSOR_MOVE:
        return @"CM";
      case PAN_GESTURE:
        return @"PAN";
      case PAN_GESTURE_TWO_FINGERS:
        return @"PAN2F";
      case PINCH_GESTURE:
        return @"PINCH";
      case WHEEL:
        return @"WHEEL";
      case LEFT_BUTTON_DOWN:
        return @"LB-DOWN";
      case LEFT_BUTTON_UP:
        return @"LB-UP";
      case PENCIL_TAP:
        return @"PENCIL-TAP";
    }
    BLI_assert_unreachable();
    return @"Event undefined";
  }
};

/* GHOSTUITapGesture interface for capturing taps. */
@interface GHOSTUITapGestureRecognizer : UITapGestureRecognizer

- (CGPoint)getScaledTouchPoint:(GHOST_WindowIOS *)window;

@end

@implementation GHOSTUITapGestureRecognizer

- (CGPoint)getScaledTouchPoint:(GHOST_WindowIOS *)window
{
  CGPoint touch_point = [self locationInView:window->getView()];
  return window->scalePointToWindow(touch_point);
}

@end

/* GHOSTUITapGesture interface for capturing taps. */
@interface GHOSTUIPanGestureRecognizer : UIPanGestureRecognizer
{
  CGPoint cached_translation;
}
- (CGPoint)getScaledTouchPoint:(GHOST_WindowIOS *)window;
- (CGPoint)getScaledTranslation:(GHOST_WindowIOS *)window;

- (void)setCachedTranslation:(CGPoint)translation;
- (CGPoint)getCachedTranslation;
@end

@implementation GHOSTUIPanGestureRecognizer

- (CGPoint)getScaledTouchPoint:(GHOST_WindowIOS *)window
{
  CGPoint touch_point = [self locationInView:window->getView()];
  return window->scalePointToWindow(touch_point);
}

- (CGPoint)getScaledTranslation:(GHOST_WindowIOS *)window
{
  CGPoint translation = [self translationInView:window->getView()];
  return window->scalePointToWindow(translation);
}

- (CGPoint)getRelativeTranslation:(CGPoint)translation
{
  CGPoint relative_translation;
  relative_translation.x = translation.x - cached_translation.x;
  relative_translation.y = translation.y - cached_translation.y;
  return relative_translation;
}

- (void)setCachedTranslation:(CGPoint)translation
{
  cached_translation = translation;
}

- (CGPoint)getCachedTranslation
{
  return cached_translation;
}
@end

@interface GHOSTUIHoverGestureRecognizer : UIHoverGestureRecognizer
- (CGPoint)getScaledTouchPoint:(GHOST_WindowIOS *)window;
@end

@implementation GHOSTUIHoverGestureRecognizer

- (CGPoint)getScaledTouchPoint:(GHOST_WindowIOS *)window
{
  CGPoint touch_point = [self locationInView:window->getView()];
  return window->scalePointToWindow(touch_point);
}
@end

@interface GHOSTUIPinchGestureRecognizer : UIPinchGestureRecognizer
{
  CGFloat cached_distance;
}
- (CGPoint)getScaledTouchPoint:(GHOST_WindowIOS *)window touch_id:(int)touch_id;
- (CGFloat)getScaledDistance:(GHOST_WindowIOS *)window;
- (CGPoint)getPinchMidpoint:(GHOST_WindowIOS *)window;
- (void)setCachedDistance:(CGFloat)distance;
- (CGFloat)getCachedDistance;
@end

@implementation GHOSTUIPinchGestureRecognizer
- (CGPoint)getScaledTouchPoint:(GHOST_WindowIOS *)window touch_id:(int)touch_id
{
  CGPoint touch_point = [self locationOfTouch:touch_id inView:window->getView()];
  return window->scalePointToWindow(touch_point);
}

- (CGFloat)getScaledDistance:(GHOST_WindowIOS *)window
{
  CGPoint touch_point0 = [self locationOfTouch:0 inView:window->getView()];
  CGPoint touch_point1 = [self locationOfTouch:1 inView:window->getView()];
  touch_point0 = window->scalePointToWindow(touch_point0);
  touch_point1 = window->scalePointToWindow(touch_point1);
  float dx = touch_point1.x - touch_point0.x;
  float dy = touch_point1.y - touch_point0.y;
  CGFloat point_distance = sqrt(dx * dx + dy * dy);
  return point_distance;
}

- (CGPoint)getPinchMidpoint:(GHOST_WindowIOS *)window
{
  CGPoint touch_point0 = [self locationOfTouch:0 inView:window->getView()];
  CGPoint touch_point1 = [self locationOfTouch:1 inView:window->getView()];
  touch_point0 = window->scalePointToWindow(touch_point0);
  touch_point1 = window->scalePointToWindow(touch_point1);
  CGPoint midPoint = CGPointMake((touch_point0.x + touch_point1.x) / 2.0f,
                                 (touch_point0.y + touch_point1.y) / 2.0f);
  return midPoint;
}

- (void)setCachedDistance:(CGFloat)distance
{
  cached_distance = distance;
}

- (CGFloat)getCachedDistance
{
  return cached_distance;
}
@end

@class GHOSTUIKeyInputView;

/** What the on-screen keyboard is typing into. */
enum class KeyInputRequest {
  None,
  /** An editor taking key events directly (e.g. the text editor or console), requested by the WM
   * on a tap, see #setOnScreenKeyInput. */
  Editor,
  /** A text button being edited, see #popupOnScreenKeyboard. */
  TextButton,
};

/** Part of the window to keep above the on-screen keyboard, in points from the top. */
struct KeyInputTarget {
  CGFloat top;
  CGFloat bottom;
};

/* GHOSTUIWindow interface. */
@interface GHOSTUIWindow : UIWindow <UIGestureRecognizerDelegate, UIPencilInteractionDelegate>
{
  GHOST_SystemIOS *system;
  GHOST_WindowIOS *window;

  GHOSTUITapGestureRecognizer *tap_gesture_recognizer;
  GHOSTUITapGestureRecognizer *tap2f_gesture_recognizer;
  GHOSTUITapGestureRecognizer *tap3f_gesture_recognizer;
  GHOSTUITapGestureRecognizer *tap4f_gesture_recognizer;
  GHOSTUIPanGestureRecognizer *pan_gesture_recognizer;
  GHOSTUIPanGestureRecognizer *pan2f_gesture_recognizer;
  GHOSTUIPinchGestureRecognizer *zoom_gesture_recognizer;
  GHOSTUIHoverGestureRecognizer *hover_gesture_recognizer;
  UIPencilInteraction *pencil_interaction;
  UIScreenEdgePanGestureRecognizer *edge_swipe_left;
  UIScreenEdgePanGestureRecognizer *edge_swipe_right;

  GHOSTUIPanGestureRecognizer *wheel_gesture_recognizer;
  GHOSTUIPanGestureRecognizer *trackpad_scroll_gesture_recognizer;
  GHOSTUIPinchGestureRecognizer *trackpad_zoom_gesture_recognizer;

  /* Data from the Apple pencil */
  UITouch *current_pencil_touch;
  GHOST_TabletData tablet_data;

  /* Keyboard handling, typing is sent as key events, see #GHOSTUIKeyInputView. */
  GHOSTUIKeyInputView *key_input_view;
  KeyInputRequest key_input_request;
  /* Accessory bar above the on-screen keyboard, holding #key_input_toolbar. */
  UIView *key_input_bar;
  UIToolbar *key_input_toolbar;
  /* Where an editor was tapped to request key input, in cursor event coordinates. The cursor is
   * moved back there before each key, see #keyInputMoveCursorToTarget. */
  CGPoint key_input_location;
  /* Unset until known: a text button reports its extent and an editor its caret when drawn. */
  std::optional<KeyInputTarget> key_input_target;
  /* How much of the window the on-screen keyboard and its accessory bar cover, zero while it's
   * hidden or floating. */
  CGFloat keyboard_overlap;
}

- (void)setSystemAndWindowIOS:(GHOST_SystemIOS *)sysCocoa windowIOS:(GHOST_WindowIOS *)winCocoa;

/* Blender event generation. */
- (void)generateUserInputEvents:(const UserInputEvent &)event_info;

/* Gesture recognizers. */
- (void)registerGestureRecognizers;
- (BOOL)gestureRecognizer:(UIGestureRecognizer *)gestureRecognizer
    shouldRecognizeSimultaneouslyWithGestureRecognizer:
        (UIGestureRecognizer *)otherGestureRecognizer;
- (void)handleTap:(GHOSTUITapGestureRecognizer *)sender;
- (void)handlePan:(GHOSTUIPanGestureRecognizer *)sender;
- (void)handlePan2f:(GHOSTUIPanGestureRecognizer *)sender;
- (void)handleZoom:(GHOSTUIPinchGestureRecognizer *)sender;
- (CGPoint)getCursorPoint;
- (void)handleIndirectScroll:(GHOSTUIPanGestureRecognizer *)sender;
- (void)handleTrackpadZoom:(GHOSTUIPinchGestureRecognizer *)sender;

/* Keyboard press event callbacks. */
- (void)pressesBegan:(NSSet<UIPress *> *)presses withEvent:(UIPressesEvent *)event;
- (void)pressesChanged:(NSSet<UIPress *> *)presses withEvent:(UIPressesEvent *)event;
- (void)pressesEnded:(NSSet<UIPress *> *)presses withEvent:(UIPressesEvent *)event;
- (void)pressesCancelled:(NSSet<UIPress *> *)presses withEvent:(UIPressesEvent *)event;

/* On-screen keyboard handling. */
- (GHOST_TSuccess)popupOnScreenKeyboard:(const GHOST_KeyboardProperties &)keyboard_properties;
- (GHOST_TSuccess)hideOnScreenKeyboard;
- (GHOST_TSuccess)setOnScreenKeyInput:(bool)active x:(int32_t)x y:(int32_t)y;
- (void)setKeyInputCaretBottom:(CGFloat)bottom height:(CGFloat)height;
- (void)detachWindowIOS;

/* Called by #GHOSTUIKeyInputView. */
- (bool)hasKeyInputRequest;
- (void)keyInputPushKey:(GHOST_TKey)key utf8:(const char *)utf8_buf;
- (void)keyInputInsertText:(NSString *)text;
- (void)keyInputDidResign;
- (void)handlePresses:(NSSet<UIPress *> *)presses;

- (const GHOST_TabletData)getTabletData;
@end

/* Position in the document of #GHOSTUIKeyInputView. */
@interface GHOSTUITextPosition : UITextPosition
@property(nonatomic, readonly) NSInteger offset;
+ (instancetype)positionWithOffset:(NSInteger)offset;
@end

@implementation GHOSTUITextPosition
+ (instancetype)positionWithOffset:(NSInteger)offset
{
  GHOSTUITextPosition *position = [[[GHOSTUITextPosition alloc] init] autorelease];
  position->_offset = offset;
  return position;
}
@end

/* Range in the document of #GHOSTUIKeyInputView. */
@interface GHOSTUITextRange : UITextRange
+ (instancetype)rangeWithStart:(NSInteger)start end:(NSInteger)end;
@end

@implementation GHOSTUITextRange
{
  GHOSTUITextPosition *start_;
  GHOSTUITextPosition *end_;
}

+ (instancetype)rangeWithStart:(NSInteger)start end:(NSInteger)end
{
  GHOSTUITextRange *range = [[[GHOSTUITextRange alloc] init] autorelease];
  range->start_ = [[GHOSTUITextPosition positionWithOffset:MIN(start, end)] retain];
  range->end_ = [[GHOSTUITextPosition positionWithOffset:MAX(start, end)] retain];
  return range;
}

- (void)dealloc
{
  [start_ release];
  [end_ release];
  [super dealloc];
}

- (UITextPosition *)start
{
  return start_;
}

- (UITextPosition *)end
{
  return end_;
}

- (BOOL)isEmpty
{
  return start_.offset == end_.offset;
}
@end

static NSInteger text_offset(UITextPosition *position)
{
  return ((GHOSTUITextPosition *)position).offset;
}

/* Invisible first responder that brings up the on-screen keyboard. There is no text field, with
 * typing sent as key events and the edited button or editor displaying the changes directly.
 *
 * The keyboard only repeats a held delete key while it sees text before the caret, so the document
 * UIKit sees is a placeholder character followed by any text being composed (e.g. kana before
 * conversion). It's only sent to Blender once composed. */
@interface GHOSTUIKeyInputView : UIView <UITextInput>
@property(nonatomic) UIKeyboardType keyboardType;
/* Shown above the keyboard, owned by the window. */
@property(nonatomic, assign) UIView *accessoryView;
- (void)cancelComposition;
- (void)commitComposition;
@end

static NSString *const key_input_placeholder = @"_";

@implementation GHOSTUIKeyInputView
{
  NSString *marked_text_;
  NSRange marked_selected_range_;
  NSDictionary *marked_text_style_;
  UITextInputStringTokenizer *tokenizer_;
  id<UITextInputDelegate> input_delegate_;
}

- (instancetype)initWithFrame:(CGRect)frame
{
  self = [super initWithFrame:frame];
  if (self) {
    /* Empty the shortcut row, its undo, redo and paste act on UIKit's text editing rather than
     * Blender's. */
    self.inputAssistantItem.leadingBarButtonGroups = @[];
    self.inputAssistantItem.trailingBarButtonGroups = @[];
  }
  return self;
}

- (void)dealloc
{
  [marked_text_ release];
  [marked_text_style_ release];
  [tokenizer_ release];
  [super dealloc];
}

/* Only when requested, so UIKit restoring focus by itself can't bring up a keyboard that Blender
 * has no way to hide. */
- (BOOL)canBecomeFirstResponder
{
  return [(GHOSTUIWindow *)self.window hasKeyInputRequest];
}

- (BOOL)resignFirstResponder
{
  const BOOL did_resign = [super resignFirstResponder];
  if (did_resign) {
    [(GHOSTUIWindow *)self.window keyInputDidResign];
  }
  return did_resign;
}

- (UIView *)inputAccessoryView
{
  return self.accessoryView;
}

/* Drop text being composed, e.g. when typing moves to another button or editor. */
- (void)cancelComposition
{
  if (marked_text_) {
    [input_delegate_ textWillChange:self];
    [self setMarkedText:nil selectedRange:NSMakeRange(0, 0)];
    [input_delegate_ textDidChange:self];
  }
}

/* Type text being composed, e.g. before a key from the accessory bar. */
- (void)commitComposition
{
  if (marked_text_) {
    [input_delegate_ textWillChange:self];
    [self unmarkText];
    [input_delegate_ textDidChange:self];
  }
}

- (NSString *)documentText
{
  return marked_text_ ? [key_input_placeholder stringByAppendingString:marked_text_] :
                        key_input_placeholder;
}

#pragma mark - UIKeyInput

- (BOOL)hasText
{
  return YES;
}

- (void)insertText:(NSString *)text
{
  /* Replaces the text being composed. */
  [self setMarkedText:nil selectedRange:NSMakeRange(0, 0)];
  [(GHOSTUIWindow *)self.window keyInputInsertText:text];
}

- (void)deleteBackward
{
  if (marked_text_) {
    const NSRange last = [marked_text_
        rangeOfComposedCharacterSequenceAtIndex:marked_text_.length - 1];
    NSString *text = [marked_text_ substringToIndex:last.location];
    [self setMarkedText:text selectedRange:NSMakeRange(text.length, 0)];
    return;
  }
  [(GHOSTUIWindow *)self.window keyInputPushKey:GHOST_kKeyBackSpace utf8:nullptr];
}

#pragma mark - UITextInput

/* Only text being composed is ever changed in the document. */

- (NSString *)textInRange:(UITextRange *)range
{
  NSString *text = [self documentText];
  const NSInteger start = MAX(0, MIN(text_offset(range.start), NSInteger(text.length)));
  const NSInteger end = MAX(start, MIN(text_offset(range.end), NSInteger(text.length)));
  return [text substringWithRange:NSMakeRange(start, end - start)];
}

- (void)replaceRange:(UITextRange *)range withText:(NSString *)text
{
  const NSInteger length = [self documentText].length;
  const NSInteger start = MAX(0, MIN(text_offset(range.start), length));
  const NSInteger end = MAX(start, MIN(text_offset(range.end), length));
  const NSInteger composed_start = key_input_placeholder.length;

  /* The range before the composed text stands for Blender's text, send a Backspace for each
   * character of it. */
  for (NSInteger i = start; i < MIN(end, composed_start); i++) {
    [(GHOSTUIWindow *)self.window keyInputPushKey:GHOST_kKeyBackSpace utf8:nullptr];
  }

  if (marked_text_) {
    const NSInteger marked_start = MAX(start, composed_start) - composed_start;
    const NSInteger marked_end = MAX(end, composed_start) - composed_start;
    NSString *marked = [marked_text_
        stringByReplacingCharactersInRange:NSMakeRange(marked_start, marked_end - marked_start)
                                withString:text];
    [self setMarkedText:marked selectedRange:NSMakeRange(marked_start + text.length, 0)];
  }
  else {
    [self insertText:text];
  }
}

- (UITextRange *)selectedTextRange
{
  const NSInteger composed_start = key_input_placeholder.length;
  if (marked_text_) {
    return [GHOSTUITextRange rangeWithStart:composed_start + marked_selected_range_.location
                                        end:composed_start + NSMaxRange(marked_selected_range_)];
  }
  return [GHOSTUITextRange rangeWithStart:composed_start end:composed_start];
}

- (void)setSelectedTextRange:(UITextRange *)range
{
  /* Blender's caret isn't known here, the caret can only move within the text being composed. */
  if (marked_text_) {
    const NSInteger composed_start = key_input_placeholder.length;
    const NSInteger length = marked_text_.length;
    const NSInteger start = MAX(0, MIN(text_offset(range.start) - composed_start, length));
    const NSInteger end = MAX(start, MIN(text_offset(range.end) - composed_start, length));
    marked_selected_range_ = NSMakeRange(start, end - start);
  }
}

- (UITextRange *)markedTextRange
{
  if (!marked_text_) {
    return nil;
  }
  const NSInteger composed_start = key_input_placeholder.length;
  return [GHOSTUITextRange rangeWithStart:composed_start end:composed_start + marked_text_.length];
}

- (NSDictionary<NSAttributedStringKey, id> *)markedTextStyle
{
  return marked_text_style_;
}

- (void)setMarkedTextStyle:(NSDictionary<NSAttributedStringKey, id> *)style
{
  [marked_text_style_ release];
  marked_text_style_ = [style copy];
}

- (void)setMarkedText:(NSString *)marked_text selectedRange:(NSRange)selected_range
{
  [marked_text_ release];
  marked_text_ = marked_text.length ? [marked_text copy] : nil;
  marked_selected_range_ = marked_text_ ? selected_range : NSMakeRange(0, 0);
}

- (void)unmarkText
{
  if (!marked_text_) {
    return;
  }
  NSString *text = [[marked_text_ retain] autorelease];
  [self setMarkedText:nil selectedRange:NSMakeRange(0, 0)];
  [(GHOSTUIWindow *)self.window keyInputInsertText:text];
}

- (UITextPosition *)beginningOfDocument
{
  return [GHOSTUITextPosition positionWithOffset:0];
}

- (UITextPosition *)endOfDocument
{
  return [GHOSTUITextPosition positionWithOffset:[self documentText].length];
}

- (UITextRange *)textRangeFromPosition:(UITextPosition *)from_position
                            toPosition:(UITextPosition *)to_position
{
  return [GHOSTUITextRange rangeWithStart:text_offset(from_position) end:text_offset(to_position)];
}

- (UITextPosition *)positionFromPosition:(UITextPosition *)position offset:(NSInteger)offset
{
  const NSInteger result = text_offset(position) + offset;
  if (result < 0 || result > NSInteger([self documentText].length)) {
    return nil;
  }
  return [GHOSTUITextPosition positionWithOffset:result];
}

- (UITextPosition *)positionFromPosition:(UITextPosition *)position
                             inDirection:(UITextLayoutDirection)direction
                                  offset:(NSInteger)offset
{
  const bool backward = ELEM(direction, UITextLayoutDirectionLeft, UITextLayoutDirectionUp);
  return [self positionFromPosition:position offset:backward ? -offset : offset];
}

- (NSComparisonResult)comparePosition:(UITextPosition *)position toPosition:(UITextPosition *)other
{
  const NSInteger a = text_offset(position), b = text_offset(other);
  return (a < b) ? NSOrderedAscending : (a > b) ? NSOrderedDescending : NSOrderedSame;
}

- (NSInteger)offsetFromPosition:(UITextPosition *)from toPosition:(UITextPosition *)to_position
{
  return text_offset(to_position) - text_offset(from);
}

- (id<UITextInputDelegate>)inputDelegate
{
  return input_delegate_;
}

- (void)setInputDelegate:(id<UITextInputDelegate>)input_delegate
{
  input_delegate_ = input_delegate;
}

- (id<UITextInputTokenizer>)tokenizer
{
  if (!tokenizer_) {
    tokenizer_ = [[UITextInputStringTokenizer alloc] initWithTextInput:self];
  }
  return tokenizer_;
}

- (UITextPosition *)positionWithinRange:(UITextRange *)range
                    farthestInDirection:(UITextLayoutDirection)direction
{
  const bool backward = ELEM(direction, UITextLayoutDirectionLeft, UITextLayoutDirectionUp);
  return backward ? range.start : range.end;
}

- (UITextRange *)characterRangeByExtendingPosition:(UITextPosition *)position
                                       inDirection:(UITextLayoutDirection)direction
{
  const bool backward = ELEM(direction, UITextLayoutDirectionLeft, UITextLayoutDirectionUp);
  UITextPosition *other = [self positionFromPosition:position offset:backward ? -1 : 1];
  return [self textRangeFromPosition:position toPosition:other ? other : position];
}

- (NSWritingDirection)baseWritingDirectionForPosition:(UITextPosition *)position
                                          inDirection:(UITextStorageDirection)direction
{
  return NSWritingDirectionNatural;
}

- (void)setBaseWritingDirection:(NSWritingDirection)writing_direction forRange:(UITextRange *)range
{
}

/* The document isn't drawn, so has no geometry. */

- (CGRect)firstRectForRange:(UITextRange *)range
{
  return CGRectZero;
}

- (CGRect)caretRectForPosition:(UITextPosition *)position
{
  return CGRectZero;
}

- (NSArray<UITextSelectionRect *> *)selectionRectsForRange:(UITextRange *)range
{
  return @[];
}

- (UITextPosition *)closestPositionToPoint:(CGPoint)point
{
  return [self endOfDocument];
}

- (UITextPosition *)closestPositionToPoint:(CGPoint)point withinRange:(UITextRange *)range
{
  return range.end;
}

- (UITextRange *)characterRangeAtPoint:(CGPoint)point
{
  return nil;
}

/* Names and code are typed here, don't let the keyboard change the text. */
- (UITextAutocapitalizationType)autocapitalizationType
{
  return UITextAutocapitalizationTypeNone;
}

- (UITextAutocorrectionType)autocorrectionType
{
  return UITextAutocorrectionTypeNo;
}

- (UITextSpellCheckingType)spellCheckingType
{
  return UITextSpellCheckingTypeNo;
}

- (UITextSmartQuotesType)smartQuotesType
{
  return UITextSmartQuotesTypeNo;
}

- (UITextSmartDashesType)smartDashesType
{
  return UITextSmartDashesTypeNo;
}

- (UITextSmartInsertDeleteType)smartInsertDeleteType
{
  return UITextSmartInsertDeleteTypeNo;
}

/* This view stays first responder while a hardware keyboard is connected, so its key presses
 * arrive here. Super isn't called, which would also type them as text. */
- (void)pressesBegan:(NSSet<UIPress *> *)presses withEvent:(UIPressesEvent *)event
{
  [(GHOSTUIWindow *)self.window handlePresses:presses];
}

- (void)pressesChanged:(NSSet<UIPress *> *)presses withEvent:(UIPressesEvent *)event
{
  [(GHOSTUIWindow *)self.window handlePresses:presses];
}

- (void)pressesEnded:(NSSet<UIPress *> *)presses withEvent:(UIPressesEvent *)event
{
  [(GHOSTUIWindow *)self.window handlePresses:presses];
}

- (void)pressesCancelled:(NSSet<UIPress *> *)presses withEvent:(UIPressesEvent *)event
{
  [(GHOSTUIWindow *)self.window handlePresses:presses];
}

@end

@implementation GHOSTUIWindow
- (void)setSystemAndWindowIOS:(GHOST_SystemIOS *)sys windowIOS:(GHOST_WindowIOS *)win
{
  system = sys;
  window = win;
  current_pencil_touch = nil;
  tablet_data = GHOST_TABLET_DATA_NONE;
  key_input_request = KeyInputRequest::None;
  keyboard_overlap = 0.0f;

  key_input_view = [[GHOSTUIKeyInputView alloc] initWithFrame:CGRectZero];
  [self addSubview:key_input_view];

  /* The toolbar sits at the top of a taller view, leaving a gap above the keyboard. */
  const CGFloat toolbar_height = 44.0f;
  const CGFloat width = self.bounds.size.width;
  CGFloat gap = 0.0f;
  if (@available(iOS 26.0, *)) {
    gap = 8.0f;
  }
  key_input_bar = [[UIView alloc] initWithFrame:CGRectMake(0, 0, width, toolbar_height + gap)];
  key_input_bar.autoresizingMask = UIViewAutoresizingFlexibleWidth;
  key_input_toolbar = [[UIToolbar alloc] initWithFrame:CGRectMake(0, 0, width, toolbar_height)];
  key_input_toolbar.autoresizingMask = UIViewAutoresizingFlexibleWidth |
                                       UIViewAutoresizingFlexibleBottomMargin;
  [key_input_bar addSubview:key_input_toolbar];

  /* Register for notifications of changes to the on-screen keyboard. */
  [[NSNotificationCenter defaultCenter] addObserver:self
                                           selector:@selector(keyboardWillChange:)
                                               name:UIKeyboardWillChangeFrameNotification
                                             object:nil];
  [[NSNotificationCenter defaultCenter] addObserver:self
                                           selector:@selector(keyboardWillChange:)
                                               name:UIKeyboardWillShowNotification
                                             object:nil];
  [[NSNotificationCenter defaultCenter] addObserver:self
                                           selector:@selector(keyboardWillChange:)
                                               name:UIKeyboardWillHideNotification
                                             object:nil];

  /* Check whether we've linked the GameController framework. */
  if (&GCKeyboardDidConnectNotification != NULL) {
    /* Register for notifications of a hardware keyboard connecting or disconnecting. */
    [[NSNotificationCenter defaultCenter] addObserver:self
                                             selector:@selector(externalKeyboardChange:)
                                                 name:GCKeyboardDidConnectNotification
                                               object:nil];

    [[NSNotificationCenter defaultCenter] addObserver:self
                                             selector:@selector(externalKeyboardChange:)
                                                 name:GCKeyboardDidDisconnectNotification
                                               object:nil];
  }
}

- (void)registerGestureRecognizers
{
  /** Create Gesture recognisers. */
  /* Tap gesture recognizer. */
  tap_gesture_recognizer = [[GHOSTUITapGestureRecognizer alloc]
      initWithTarget:self
              action:@selector(handleTap:)];
  tap_gesture_recognizer.delegate = self;
  tap_gesture_recognizer.cancelsTouchesInView = false;
  tap_gesture_recognizer.allowedTouchTypes = @[ @(UITouchTypePencil), @(UITouchTypeDirect) ];
  [window->getView() addGestureRecognizer:tap_gesture_recognizer];

  /* Two-finger tap gesture recognizer. */
  tap2f_gesture_recognizer = [[GHOSTUITapGestureRecognizer alloc]
      initWithTarget:self
              action:@selector(handleTap2F:)];
  tap2f_gesture_recognizer.delegate = self;
  tap2f_gesture_recognizer.cancelsTouchesInView = false;
  tap2f_gesture_recognizer.delaysTouchesBegan = YES;
  tap2f_gesture_recognizer.numberOfTouchesRequired = 2;
  tap2f_gesture_recognizer.allowedTouchTypes = @[ @(UITouchTypePencil), @(UITouchTypeDirect) ];
  [window->getView() addGestureRecognizer:tap2f_gesture_recognizer];

  /* Three-finger tap gesture recognizer. */
  tap3f_gesture_recognizer = [[GHOSTUITapGestureRecognizer alloc]
      initWithTarget:self
              action:@selector(handleTap3F:)];
  tap3f_gesture_recognizer.delegate = self;
  tap3f_gesture_recognizer.cancelsTouchesInView = false;
  tap3f_gesture_recognizer.delaysTouchesBegan = YES;
  tap3f_gesture_recognizer.numberOfTouchesRequired = 3;
  tap3f_gesture_recognizer.allowedTouchTypes = @[ @(UITouchTypePencil), @(UITouchTypeDirect) ];
  [window->getView() addGestureRecognizer:tap3f_gesture_recognizer];

  /* Four-finger tap gesture recognizer. */
  tap4f_gesture_recognizer = [[GHOSTUITapGestureRecognizer alloc]
      initWithTarget:self
              action:@selector(handleTap4F:)];
  tap4f_gesture_recognizer.delegate = self;
  tap4f_gesture_recognizer.cancelsTouchesInView = false;
  tap4f_gesture_recognizer.delaysTouchesBegan = YES;
  tap4f_gesture_recognizer.numberOfTouchesRequired = 4;
  tap4f_gesture_recognizer.allowedTouchTypes = @[ @(UITouchTypePencil), @(UITouchTypeDirect) ];
  [window->getView() addGestureRecognizer:tap4f_gesture_recognizer];

  /* Pan gesture recognizer - static UI. */
  pan_gesture_recognizer = [[GHOSTUIPanGestureRecognizer alloc]
      initWithTarget:self
              action:@selector(handlePan:)];
  pan_gesture_recognizer.delegate = self;
  pan_gesture_recognizer.cancelsTouchesInView = false;
  /* Allow scrolling only with a single finger. */
  pan_gesture_recognizer.minimumNumberOfTouches = 1;
  pan_gesture_recognizer.maximumNumberOfTouches = 1;
  /* Allow finger and pencil. */
  pan_gesture_recognizer.allowedTouchTypes = @[ @(UITouchTypePencil), @(UITouchTypeDirect) ];
  [window->getView() addGestureRecognizer:pan_gesture_recognizer];

  /* Pan gesture recognizer - two fingers 3D UI. */
  pan2f_gesture_recognizer = [[GHOSTUIPanGestureRecognizer alloc]
      initWithTarget:self
              action:@selector(handlePan2f:)];
  pan2f_gesture_recognizer.delegate = self;
  pan2f_gesture_recognizer.cancelsTouchesInView = false;
  /* Two finger gestures only.  */
  pan2f_gesture_recognizer.minimumNumberOfTouches = 2;
  pan2f_gesture_recognizer.maximumNumberOfTouches = 2;
  pan2f_gesture_recognizer.allowedTouchTypes = @[ @(UITouchTypePencil), @(UITouchTypeDirect) ];
  [window->getView() addGestureRecognizer:pan2f_gesture_recognizer];

  /* Indirect pointer scrolling, Mouse wheels report discrete scrolls
   * and trackpads continuous ones, so use one recognizer per type. */
  wheel_gesture_recognizer = [[GHOSTUIPanGestureRecognizer alloc]
      initWithTarget:self
              action:@selector(handleIndirectScroll:)];
  wheel_gesture_recognizer.delegate = self;
  wheel_gesture_recognizer.cancelsTouchesInView = false;
  wheel_gesture_recognizer.allowedTouchTypes = @[ @(UITouchTypeIndirectPointer) ];
  wheel_gesture_recognizer.allowedScrollTypesMask = UIScrollTypeMaskDiscrete;
  [window->getView() addGestureRecognizer:wheel_gesture_recognizer];

  trackpad_scroll_gesture_recognizer = [[GHOSTUIPanGestureRecognizer alloc]
      initWithTarget:self
              action:@selector(handleIndirectScroll:)];
  trackpad_scroll_gesture_recognizer.delegate = self;
  trackpad_scroll_gesture_recognizer.cancelsTouchesInView = false;
  trackpad_scroll_gesture_recognizer.allowedTouchTypes = @[ @(UITouchTypeIndirectPointer) ];
  trackpad_scroll_gesture_recognizer.allowedScrollTypesMask = UIScrollTypeMaskContinuous;
  [window->getView() addGestureRecognizer:trackpad_scroll_gesture_recognizer];

  trackpad_zoom_gesture_recognizer = [[GHOSTUIPinchGestureRecognizer alloc]
      initWithTarget:self
              action:@selector(handleTrackpadZoom:)];
  trackpad_zoom_gesture_recognizer.delegate = self;
  trackpad_zoom_gesture_recognizer.cancelsTouchesInView = false;
  trackpad_zoom_gesture_recognizer.allowedTouchTypes = @[ @(UITouchTypeIndirectPointer) ];
  [window->getView() addGestureRecognizer:trackpad_zoom_gesture_recognizer];

  /* Pinch/Zoom gesture recognizer. */
  zoom_gesture_recognizer = [[GHOSTUIPinchGestureRecognizer alloc]
      initWithTarget:self
              action:@selector(handleZoom:)];
  zoom_gesture_recognizer.delegate = self;
  zoom_gesture_recognizer.cancelsTouchesInView = false;
  zoom_gesture_recognizer.allowedTouchTypes = @[ @(UITouchTypePencil), @(UITouchTypeDirect) ];
  [window->getView() addGestureRecognizer:zoom_gesture_recognizer];

  /* Edge swipe. */
  edge_swipe_left = [[UIScreenEdgePanGestureRecognizer alloc]
      initWithTarget:self
              action:@selector(handleEdgeSwipe:)];
  edge_swipe_left.edges = UIRectEdgeLeft;
  edge_swipe_left.delegate = self;
  edge_swipe_left.allowedTouchTypes = @[ @(UITouchTypePencil), @(UITouchTypeDirect) ];
  [window->getView() addGestureRecognizer:edge_swipe_left];

  edge_swipe_right = [[UIScreenEdgePanGestureRecognizer alloc]
      initWithTarget:self
              action:@selector(handleEdgeSwipe:)];
  edge_swipe_right.edges = UIRectEdgeRight;
  edge_swipe_right.delegate = self;
  edge_swipe_right.allowedTouchTypes = @[ @(UITouchTypePencil), @(UITouchTypeDirect) ];
  [window->getView() addGestureRecognizer:edge_swipe_right];

  /* Apple Pencil hover recognizer. */
  hover_gesture_recognizer = [[GHOSTUIHoverGestureRecognizer alloc]
      initWithTarget:self
              action:@selector(handleHover:)];
  hover_gesture_recognizer.delegate = self;
  [window->getView() addGestureRecognizer:hover_gesture_recognizer];
  current_pencil_touch = nil;

  /**  Apple Pencil double-tap. */
  pencil_interaction = [[UIPencilInteraction alloc] init];
  pencil_interaction.delegate = self;
  [window->getView() addInteraction:pencil_interaction];
}

/* Turn the user inputs into Blender events.
 * We batch up the events rather than send them directly in the gesture
 * recognisers to ensure we don't interleave events if we detect simultaneous
 * inputs. */
- (void)generateUserInputEvents:(const UserInputEvent &)event_info
{
  /* Lock access to ensure all input-events are received sequentially. */
  @synchronized(self) {
    for (int i = 0; i < event_info.num_events; i++) {
      UserInputEvent::EventTypes event_type = event_info.event_list[i];
      IOS_INPUT_LOG(@"%d-%@ %f,%f",
                    i,
                    event_info.getEventTypeDesc(event_type),
                    event_info.location.x,
                    event_info.location.y);
      switch (event_type) {
        case UserInputEvent::EventTypes::CURSOR_MOVE:
          system->pushEvent(std::make_unique<GHOST_EventCursor>(system->getMilliSeconds(),
                                                                GHOST_kEventCursorMove,
                                                                window,
                                                                event_info.location.x,
                                                                event_info.location.y,
                                                                tablet_data));
          break;
        case UserInputEvent::EventTypes::PAN_GESTURE:
          system->pushEvent(std::make_unique<GHOST_EventTrackpad>(system->getMilliSeconds(),
                                                                  window,
                                                                  GHOST_kTrackpadEventScroll,
                                                                  event_info.location.x,
                                                                  event_info.location.y,
                                                                  event_info.translation.x,
                                                                  event_info.translation.y,
                                                                  false));
          break;
        case UserInputEvent::EventTypes::PAN_GESTURE_TWO_FINGERS:
          system->pushEvent(std::make_unique<GHOST_EventTrackpad>(system->getMilliSeconds(),
                                                                  window,
                                                                  GHOST_kTrackpadEventScroll,
                                                                  event_info.location.x,
                                                                  event_info.location.y,
                                                                  event_info.translation.x,
                                                                  event_info.translation.y,
                                                                  true));
          break;
        case UserInputEvent::EventTypes::WHEEL:
          if (event_info.translation.y != 0.0f) {
            system->pushEvent(
                std::make_unique<GHOST_EventWheel>(system->getMilliSeconds(),
                                                   window,
                                                   GHOST_kEventWheelAxisVertical,
                                                   event_info.translation.y > 0.0f ? 1 : -1));
          }
          if (event_info.translation.x != 0.0f) {
            system->pushEvent(
                std::make_unique<GHOST_EventWheel>(system->getMilliSeconds(),
                                                   window,
                                                   GHOST_kEventWheelAxisHorizontal,
                                                   event_info.translation.x > 0.0f ? 1 : -1));
          }
          break;
        case UserInputEvent::EventTypes::LEFT_BUTTON_DOWN:
          system->pushEvent(std::make_unique<GHOST_EventButton>(system->getMilliSeconds(),
                                                                GHOST_kEventButtonDown,
                                                                window,
                                                                GHOST_kButtonMaskLeft,
                                                                tablet_data));
          break;
        case UserInputEvent::EventTypes::LEFT_BUTTON_UP:
          system->pushEvent(std::make_unique<GHOST_EventButton>(system->getMilliSeconds(),
                                                                GHOST_kEventButtonUp,
                                                                window,
                                                                GHOST_kButtonMaskLeft,
                                                                tablet_data));
          break;
        case UserInputEvent::EventTypes::PINCH_GESTURE:
          system->pushEvent(std::make_unique<GHOST_EventTrackpad>(system->getMilliSeconds(),
                                                                  window,
                                                                  GHOST_kTrackpadEventMagnify,
                                                                  event_info.location.x,
                                                                  event_info.location.y,
                                                                  event_info.distance,
                                                                  0,
                                                                  false));
          break;
        case UserInputEvent::EventTypes::PENCIL_TAP:
          /* Simulate clicking with the right mouse button. */
          system->pushEvent(std::make_unique<GHOST_EventButton>(system->getMilliSeconds(),
                                                                GHOST_kEventButtonDown,
                                                                window,
                                                                GHOST_kButtonMaskRight,
                                                                tablet_data));
          break;
        default:
          GHOST_ASSERT(FALSE, "GHOST_SystemIOS::generateUserInputEvents unsupported event type");
      }
    }
  }
}

/* Allow simultaneous gestures for two finger pans and zooms but nothing else. */
- (BOOL)gestureRecognizer:(UIGestureRecognizer *)gestureRecognizer
    shouldRecognizeSimultaneouslyWithGestureRecognizer:
        (UIGestureRecognizer *)otherGestureRecognizer
{
  if (gestureRecognizer == pan2f_gesture_recognizer &&
      otherGestureRecognizer == zoom_gesture_recognizer)
  {
    return YES;
  }
  if (gestureRecognizer == pan_gesture_recognizer &&
      otherGestureRecognizer == zoom_gesture_recognizer)
  {
    return YES;
  }
  return NO;
}

/* Override touch methods to capture the UITouch object. */
- (void)touchesBegan:(NSSet<UITouch *> *)touches withEvent:(UIEvent *)event
{
  [super touchesBegan:touches withEvent:event];

  for (UITouch *touch in touches) {
    if (touch.type == UITouchTypePencil) {
      current_pencil_touch = touch;
      break;
    }
    if (touch.type == UITouchTypeIndirectPointer) {
      GHOST_IOSMouseEventData data = {touch, event.buttonMask};
      system->handleMouseEvent(&data);
      break;
    }
  }
}

/* Get updated tablet data. */
- (void)touchesMoved:(NSSet<UITouch *> *)touches withEvent:(UIEvent *)event
{
  [super touchesMoved:touches withEvent:event];

  for (UITouch *touch in touches) {
    if (touch.type == UITouchTypePencil && current_pencil_touch) {
      current_pencil_touch = touch;

      tablet_data.Active = GHOST_kTabletModeStylus;

      /* Map apple pessure Range to Blender range: 0.0 (not touching) to 1.0 (full pressure). */
      tablet_data.Pressure = current_pencil_touch.force /
                             current_pencil_touch.maximumPossibleForce;

      CGFloat azimuthAngle = [current_pencil_touch azimuthAngleInView:window->getView()];
      CGFloat altitudeAngle = [current_pencil_touch altitudeAngle];

      /* Calculate the maximum possible tilt (1.0) when altitude is 0. */
      CGFloat maxTilt = cos(0);

      /* Convert to x and y tilt - range -1.0 (left) to +1.0 (right). */
      tablet_data.Xtilt = sin(azimuthAngle) * cos(altitudeAngle) / maxTilt;
      tablet_data.Ytilt = -cos(azimuthAngle) * cos(altitudeAngle) / maxTilt;
      IOS_INPUT_LOG(
          @"TABLET: X:%f,Y:%f,P:%f", tablet_data.Xtilt, tablet_data.Ytilt, tablet_data.Pressure);
      break;
    }
    else if (touch.type == UITouchTypeIndirectPointer) {
      GHOST_IOSMouseEventData data = {touch, event.buttonMask};
      system->handleMouseEvent(&data);
    }
  }
}

/* Reset tablet data. */
- (void)touchesEnded:(NSSet<UITouch *> *)touches withEvent:(UIEvent *)event
{
  for (UITouch *touch in touches) {
    if (touch.type == UITouchTypeIndirectPointer) {
      GHOST_IOSMouseEventData data = {touch, event.buttonMask};
      system->handleMouseEvent(&data);
    }
  }

  [super touchesEnded:touches withEvent:event];
  current_pencil_touch = nil;
  tablet_data = GHOST_TABLET_DATA_NONE;
}

/* Reset tablet data. */
- (void)touchesCancelled:(NSSet<UITouch *> *)touches withEvent:(UIEvent *)event
{
  for (UITouch *touch in touches) {
    if (touch.type == UITouchTypeIndirectPointer) {
      GHOST_IOSMouseEventData data = {touch, event.buttonMask};
      system->handleMouseEvent(&data);
    }
  }

  [super touchesCancelled:touches withEvent:event];
  current_pencil_touch = nil;
  tablet_data = GHOST_TABLET_DATA_NONE;
}

- (void)handleTap:(GHOSTUITapGestureRecognizer *)sender
{
  CGPoint touch_point = [sender getScaledTouchPoint:window];
  const bool with_pencil = current_pencil_touch != nil;
  UserInputEvent event_info(&touch_point, nullptr, nullptr, with_pencil);

  /* Send events to indicate a 'click' on event end. */
  if (sender.state == UIGestureRecognizerStateEnded) {
    event_info.add_event(UserInputEvent::EventTypes::CURSOR_MOVE);
    event_info.add_event(UserInputEvent::EventTypes::LEFT_BUTTON_DOWN);
    event_info.add_event(UserInputEvent::EventTypes::LEFT_BUTTON_UP);
  }

  [self generateUserInputEvents:event_info];
}

- (void)handleTap2F:(GHOSTUITapGestureRecognizer *)sender
{
  if (sender.state != UIGestureRecognizerStateEnded) {
    return;
  }

  CGPoint touch_point = [sender locationInView:window->getView()];
  CGFloat scale = [window->getView() contentScaleFactor];
  touch_point.x *= scale;
  touch_point.y *= scale;

  system->pushEvent(
      std::make_unique<GHOST_Event>(system->getMilliSeconds(), GHOST_kEventTwoFingerTap, window));
}

- (void)handleTap3F:(GHOSTUITapGestureRecognizer *)sender
{
  if (sender.state != UIGestureRecognizerStateEnded) {
    return;
  }

  CGPoint touch_point = [sender locationInView:window->getView()];
  CGFloat scale = [window->getView() contentScaleFactor];
  touch_point.x *= scale;
  touch_point.y *= scale;

  system->pushEvent(std::make_unique<GHOST_Event>(
      system->getMilliSeconds(), GHOST_kEventThreeFingerTap, window));
}

- (void)handleTap4F:(GHOSTUITapGestureRecognizer *)sender
{
  if (sender.state != UIGestureRecognizerStateEnded) {
    return;
  }

  CGPoint touch_point = [sender locationInView:window->getView()];
  CGFloat scale = [window->getView() contentScaleFactor];
  touch_point.x *= scale;
  touch_point.y *= scale;

  system->pushEvent(
      std::make_unique<GHOST_Event>(system->getMilliSeconds(), GHOST_kEventFourFingerTap, window));
}

- (void)handlePan:(GHOSTUIPanGestureRecognizer *)sender
{
  CGPoint touch_point = [sender getScaledTouchPoint:window];
  CGPoint translation = [sender getScaledTranslation:window];
  bool pencil_pan = current_pencil_touch ? true : false;

  UserInputEvent event_info(&touch_point, nullptr, nullptr, pencil_pan);

  if (sender.state == UIGestureRecognizerStateBegan ||
      sender.state == UIGestureRecognizerStateChanged)
  {
    /* Register initial click for click and drag support. */
    if (sender.state == UIGestureRecognizerStateBegan) {
      /* Set inital translation */
      [sender setCachedTranslation:translation];
      event_info.add_event(UserInputEvent::EventTypes::CURSOR_MOVE);
      event_info.add_event(UserInputEvent::EventTypes::LEFT_BUTTON_DOWN);
    }

    /* Calculate translation change since last begin/change event */
    CGPoint relative_translation = [sender getRelativeTranslation:translation];
    /* Update cached translation */
    [sender setCachedTranslation:translation];
    /* Send pan event if non zero */
    if (!CGPointEqualToPoint(relative_translation, CGPointMake(0.0f, 0.0f))) {
      event_info.translation = relative_translation;
      event_info.add_event(UserInputEvent::EventTypes::PAN_GESTURE);
    }

    /* Update cursor position on change */
    if (sender.state == UIGestureRecognizerStateChanged) {
      event_info.add_event(UserInputEvent::EventTypes::CURSOR_MOVE);
    }
  }

  /* Mouse release for pan. */
  if (sender.state == UIGestureRecognizerStateEnded ||
      sender.state == UIGestureRecognizerStateCancelled ||
      sender.state == UIGestureRecognizerStateFailed)
  {
    event_info.add_event(UserInputEvent::EventTypes::LEFT_BUTTON_UP);
  }
  [self generateUserInputEvents:event_info];
}

- (void)handlePan2f:(GHOSTUIPanGestureRecognizer *)sender
{
  /* Translation can be non-zero on begin event */
  if (sender.state == UIGestureRecognizerStateBegan ||
      sender.state == UIGestureRecognizerStateChanged)
  {
    CGPoint translation = [sender getScaledTranslation:window];

    /* Calculate translation relative to previous cached value. */
    CGPoint relative_translation = [sender getRelativeTranslation:translation];

    /* Cache new translation. */
    [sender setCachedTranslation:translation];

    /* Generate pan event if translation is non zero. */
    if (!CGPointEqualToPoint(relative_translation, CGPointMake(0.0f, 0.0f))) {
      CGPoint touch_point = [sender getScaledTouchPoint:window];
      bool pencil_pan = current_pencil_touch ? true : false;
      UserInputEvent event_info(&touch_point, &relative_translation, nullptr, pencil_pan);
      event_info.add_event(UserInputEvent::EventTypes::PAN_GESTURE_TWO_FINGERS);
      [self generateUserInputEvents:event_info];
    }
  }
  else if (sender.state == UIGestureRecognizerStateEnded ||
           sender.state == UIGestureRecognizerStateCancelled ||
           sender.state == UIGestureRecognizerStateFailed)
  {
    /* Set translation back to zero. */
    [sender setCachedTranslation:CGPointMake(0.0f, 0.0f)];
  }
}

/* Current pointer position in window pixels, for scroll/zoom from indirect pointers. */
- (CGPoint)getCursorPoint
{
  return [hover_gesture_recognizer getScaledTouchPoint:window];
}

/* Scrolling from an indirect pointer (external mouse or trackpad). */
- (void)handleIndirectScroll:(GHOSTUIPanGestureRecognizer *)sender
{
  if (sender.state == UIGestureRecognizerStateBegan ||
      sender.state == UIGestureRecognizerStateChanged)
  {
    CGPoint translation = [sender getScaledTranslation:window];
    CGPoint relative_translation = [sender getRelativeTranslation:translation];
    [sender setCachedTranslation:translation];

    if (!CGPointEqualToPoint(relative_translation, CGPointMake(0.0f, 0.0f))) {
      CGPoint cursor_point = [self getCursorPoint];
      UserInputEvent event_info(&cursor_point, &relative_translation, nullptr, false);
      event_info.add_event(sender == wheel_gesture_recognizer ?
                               UserInputEvent::EventTypes::WHEEL :
                               UserInputEvent::EventTypes::PAN_GESTURE_TWO_FINGERS);
      [self generateUserInputEvents:event_info];
    }
  }
  else if (sender.state == UIGestureRecognizerStateEnded ||
           sender.state == UIGestureRecognizerStateCancelled ||
           sender.state == UIGestureRecognizerStateFailed)
  {
    [sender setCachedTranslation:CGPointMake(0.0f, 0.0f)];
  }
}

/* Trackpad pinch has no touches, use the gesture scale instead (as Cocoa magnification). */
- (void)handleTrackpadZoom:(GHOSTUIPinchGestureRecognizer *)sender
{
  if (sender.state == UIGestureRecognizerStateBegan) {
    [sender setCachedDistance:sender.scale];
  }
  else if (sender.state == UIGestureRecognizerStateChanged) {
    CGFloat relative_dist = (sender.scale - [sender getCachedDistance]) * 125.0;
    [sender setCachedDistance:sender.scale];
    if (fabs(relative_dist) > 0.0) {
      CGPoint cursor_point = [self getCursorPoint];
      UserInputEvent event_info(&cursor_point, nullptr, &relative_dist, false);
      event_info.add_event(UserInputEvent::EventTypes::PINCH_GESTURE);
      [self generateUserInputEvents:event_info];
    }
  }
}

- (void)handleEdgeSwipe:(UIScreenEdgePanGestureRecognizer *)gesture
{
  if (gesture.state != UIGestureRecognizerStateEnded) {
    return;
  }

  UIView *view = window->getView();
  CGPoint location = [gesture locationInView:view];
  CGSize viewSize = view.bounds.size;

  GHOST_TTouchEventSubTypes ghostEventType;

  if (gesture.edges == UIRectEdgeLeft) {
    ghostEventType = GHOST_kTouchEventEdgeSwipeInLeft;
  }
  else if (gesture.edges == UIRectEdgeRight) {
    ghostEventType = GHOST_kTouchEventEdgeSwipeInRight;
  }
  else {
    /* For now only handle left/right. */
    return;
  }

  system->pushEvent(std::make_unique<GHOST_EventTouch>(
      system->getMilliSeconds(), window, ghostEventType, location.x, location.y));
}

- (void)handleHover:(GHOSTUIHoverGestureRecognizer *)sender
{
  if (sender.state == UIGestureRecognizerStateBegan ||
      sender.state == UIGestureRecognizerStateChanged)
  {
    /* Tablet needs to be set to stylus mode because we need
     * wmTabletData.is_motion_absolute set to true. */
    tablet_data.Active = GHOST_kTabletModeStylus;
    CGPoint hover_point = [sender getScaledTouchPoint:window];
    /* Add cursor move event. */
    UserInputEvent event_info(&hover_point, nullptr, nullptr, true);
    event_info.add_event(UserInputEvent::EventTypes::CURSOR_MOVE);
    [self generateUserInputEvents:event_info];
  }
  else if (sender.state == UIGestureRecognizerStateEnded ||
           sender.state == UIGestureRecognizerStateCancelled ||
           sender.state == UIGestureRecognizerStateFailed)
  {
    tablet_data = GHOST_TABLET_DATA_NONE;
  }
}

- (void)handleZoom:(GHOSTUIPinchGestureRecognizer *)sender
{
  /* Ignore any calls where don't have two touches to work with. */
  if ([sender numberOfTouches] < 2) {
    return;
  }

  /* Pinch/Zoom gestures */
  if (sender.state == UIGestureRecognizerStateBegan) {
    /* Set an initial distance value. */
    CGFloat point_distance = [sender getScaledDistance:window];
    [sender setCachedDistance:point_distance];
  }
  else if (sender.state == UIGestureRecognizerStateChanged) {

    /* Calculate change in distance since last event */
    CGFloat point_distance = [sender getScaledDistance:window];
    CGFloat relative_dist = point_distance - [sender getCachedDistance];

    /* Updated cached distance. */
    [sender setCachedDistance:point_distance];

    /* Send pinch/zoom event. */
    if (fabs(relative_dist) > 0.0) {
      /* Calculate midpoint between the two touch points. */
      CGPoint midPoint = [sender getPinchMidpoint:window];

      UserInputEvent event_info(&midPoint, nullptr, &relative_dist, false);
      event_info.add_event(UserInputEvent::EventTypes::PINCH_GESTURE);
      [self generateUserInputEvents:event_info];
    }
  }
  /* Nothing to do here. */
  else if (sender.state == UIGestureRecognizerStateEnded ||
           sender.state == UIGestureRecognizerStateCancelled ||
           sender.state == UIGestureRecognizerStateFailed)
  {
  }
}

- (void)pencilInteractionDidTap:(UIPencilInteraction *)interaction
{
  UserInputEvent event_info(nullptr, nullptr, nullptr, true);
  event_info.add_event(UserInputEvent::EventTypes::PENCIL_TAP);
  [self generateUserInputEvents:event_info];
}

- (void)beginFrame
{
}

- (void)endFrame
{
}

- (void)keyboardWillChange:(NSNotification *)notification
{
  /* No overlap when the keyboard hides, or is floating or split (reported as a zero frame). */
  const CGRect keyboard_rect = [self
              convertRect:[notification.userInfo[UIKeyboardFrameEndUserInfoKey] CGRectValue]
      fromCoordinateSpace:self.windowScene.screen.coordinateSpace];
  keyboard_overlap = CGRectGetHeight(CGRectIntersection(self.bounds, keyboard_rect));

  [self updateViewShift];
}

- (void)externalKeyboardChange:(NSNotification *)notification
{
  /* UIKit may not send key-ups for keys held while the keyboard disconnects. */
  if ([notification.name isEqualToString:GCKeyboardDidDisconnectNotification]) {
    system->releaseHeldKeys();
  }
  /* UIKit hides and shows the on-screen keyboard itself and the key input view stays focused,
   * only the accessory bar needs updating. */
  [self updateKeyInputBar];
}

- (void)pressesBegan:(NSSet<UIPress *> *)presses withEvent:(UIPressesEvent *)event
{
  [self handlePresses:presses];
  [super pressesBegan:presses withEvent:event];
}

- (void)pressesChanged:(NSSet<UIPress *> *)presses withEvent:(UIPressesEvent *)event
{
  [self handlePresses:presses];
  [super pressesChanged:presses withEvent:event];
}

- (void)pressesEnded:(NSSet<UIPress *> *)presses withEvent:(UIPressesEvent *)event
{
  [self handlePresses:presses];
  [super pressesEnded:presses withEvent:event];
}

- (void)pressesCancelled:(NSSet<UIPress *> *)presses withEvent:(UIPressesEvent *)event
{
  [self handlePresses:presses];
  [super pressesCancelled:presses withEvent:event];
}

- (const GHOST_TabletData)getTabletData
{
  return tablet_data;
}

- (void)dealloc
{
  [key_input_view release];
  [key_input_bar release];
  [key_input_toolbar release];
  [super dealloc];
}

/* The view's frame is undefined while it's transformed, so put it back before the window resizes
 * (e.g. on rotation). A text button reports where it ended up when it's drawn again. An editor's
 * keyboard is hidden instead, as the tapped point may now be in another editor. */
- (void)setFrame:(CGRect)frame
{
  if (window && !CGSizeEqualToSize(frame.size, self.frame.size)) {
    if (key_input_request == KeyInputRequest::Editor) {
      [self endKeyInput];
    }
    window->getView().transform = CGAffineTransformIdentity;
    key_input_target = std::nullopt;
  }
  [super setFrame:frame];
}

/* The window is being freed, stop calling into it. */
- (void)detachWindowIOS
{
  [[NSNotificationCenter defaultCenter] removeObserver:self];
  [self endKeyInput];
  window = nullptr;
  system = nullptr;
}

/* Called when editing a text button begins, and again whenever it's drawn so the view follows it
 * (e.g. after scrolling it into view or resizing the window). */
- (GHOST_TSuccess)popupOnScreenKeyboard:(const GHOST_KeyboardProperties &)keyboard_properties
{
  const CGFloat scale = window->getWindowScaleFactor();
  const CGFloat height = window->getLogicalWindowSize().height;
  const KeyInputTarget target = {height - keyboard_properties.text_ymax / scale,
                                 height - keyboard_properties.text_ymin / scale};

  if (key_input_request == KeyInputRequest::TextButton) {
    key_input_target = target;
    [self updateViewShift];
    return GHOST_kSuccess;
  }

  /* The keyboard type is only honored by the floating keyboard on iPad. */
  switch (keyboard_properties.keyboard_type) {
    case GHOST_KeyboardProperties::ascii_keyboard_type:
      key_input_view.keyboardType = UIKeyboardTypeASCIICapable;
      break;
    case GHOST_KeyboardProperties::decimal_numpad_keyboard_type:
      key_input_view.keyboardType = UIKeyboardTypeDecimalPad;
      break;
    case GHOST_KeyboardProperties::numpad_keyboard_type:
      key_input_view.keyboardType = UIKeyboardTypeNumberPad;
      break;
  }
  return [self beginKeyInput:KeyInputRequest::TextButton target:target] ? GHOST_kSuccess :
                                                                          GHOST_kFailure;
}

/* Only a text button's keyboard, an editor's is hidden by the WM with #setOnScreenKeyInput. */
- (GHOST_TSuccess)hideOnScreenKeyboard
{
  if (key_input_request == KeyInputRequest::TextButton) {
    [self endKeyInput];
  }
  return GHOST_kSuccess;
}

- (GHOST_TSuccess)setOnScreenKeyInput:(bool)active x:(int32_t)x y:(int32_t)y
{
  /* A text button keeps the keyboard until its editing ends. */
  if (key_input_request == KeyInputRequest::TextButton) {
    return GHOST_kSuccess;
  }

  if (!active) {
    if (key_input_request == KeyInputRequest::Editor) {
      [self endKeyInput];
    }
    return GHOST_kSuccess;
  }

  /* Updated on every tap, which may be on a different editor than the last one. */
  key_input_location = CGPointMake(x, y);
  if (key_input_request != KeyInputRequest::Editor || !key_input_view.isFirstResponder) {
    /* A number button may have left a numeric keyboard. */
    key_input_view.keyboardType = UIKeyboardTypeDefault;
    /* The editor reports its caret after drawing. */
    [self beginKeyInput:KeyInputRequest::Editor target:std::nullopt];
  }
  return GHOST_kSuccess;
}

- (bool)hasKeyInputRequest
{
  return key_input_request != KeyInputRequest::None;
}

/* Focus the key input view, which stays focused while a hardware keyboard is connected. UIKit
 * shows the on-screen keyboard again when it's disconnected. */
- (bool)beginKeyInput:(KeyInputRequest)request target:(std::optional<KeyInputTarget>)target
{
  [key_input_view cancelComposition];
  key_input_request = request;
  key_input_target = target;
  /* Also applies the keyboard type when already focused. */
  [self updateKeyInputBar];
  const bool focused = key_input_view.isFirstResponder || [key_input_view becomeFirstResponder];
  if (!focused) {
    key_input_request = KeyInputRequest::None;
  }
  [self updateViewShift];
  return focused;
}

/* The request is cleared first, so #keyInputDidResign doesn't finish a text button with Enter. */
- (void)endKeyInput
{
  key_input_request = KeyInputRequest::None;
  [key_input_view cancelComposition];
  [key_input_view resignFirstResponder];
}

- (void)keyInputDidResign
{
  /* Resigned by UIKit rather than #endKeyInput (e.g. with the keyboard's dismiss key): finish
   * editing a text button like Done does. The request is kept until editing ends so drawing it
   * doesn't bring the keyboard back. */
  if (key_input_request == KeyInputRequest::TextButton) {
    [key_input_view commitComposition];
    [self keyInputPushKey:GHOST_kKeyEnter utf8:nullptr];
  }
  else {
    key_input_request = KeyInputRequest::None;
  }
  [self updateViewShift];
}

/* Takes ownership of `item`, which sends `key` (stored as its tag). */
static UIBarButtonItem *key_input_bar_item(UIBarButtonItem *item, GHOST_TKey key)
{
  item.tag = key;
  return [item autorelease];
}

/* Buttons for keys the on-screen keyboard doesn't have. The bar is removed while a hardware
 * keyboard is connected, otherwise UIKit shows it at the bottom. */
- (void)updateKeyInputBar
{
  const SEL key_action = @selector(handleKeyInputBarKey:);
  const SEL control_key_action = @selector(handleKeyInputBarControlKey:);
  auto symbol_item = [&](NSString *symbol_name, SEL action, GHOST_TKey key) {
    return key_input_bar_item([[UIBarButtonItem alloc]
                                  initWithImage:[UIImage systemImageNamed:symbol_name]
                                          style:UIBarButtonItemStylePlain
                                         target:self
                                         action:action],
                              key);
  };
  auto system_item = [&](UIBarButtonSystemItem system_item, GHOST_TKey key) {
    return key_input_bar_item([[UIBarButtonItem alloc] initWithBarButtonSystemItem:system_item
                                                                            target:self
                                                                            action:key_action],
                              key);
  };

  NSMutableArray<UIBarButtonItem *> *items = [NSMutableArray arrayWithArray:@[
    symbol_item(@"arrow.left", key_action, GHOST_kKeyLeftArrow),
    symbol_item(@"arrow.up", key_action, GHOST_kKeyUpArrow),
    symbol_item(@"arrow.down", key_action, GHOST_kKeyDownArrow),
    symbol_item(@"arrow.right", key_action, GHOST_kKeyRightArrow),
    [UIBarButtonItem flexibleSpaceItem],
    symbol_item(@"scissors", control_key_action, GHOST_kKeyX),
    symbol_item(@"doc.on.doc", control_key_action, GHOST_kKeyC),
    symbol_item(@"doc.on.clipboard", control_key_action, GHOST_kKeyV),
  ]];
  if (key_input_request == KeyInputRequest::TextButton) {
    /* Each bar item can only be placed once, so this is a second spacer. */
    [items addObjectsFromArray:@[
      [UIBarButtonItem flexibleSpaceItem],
      system_item(UIBarButtonSystemItemCancel, GHOST_kKeyEsc),
      system_item(UIBarButtonSystemItemDone, GHOST_kKeyEnter),
    ]];
  }
  key_input_toolbar.items = items;

  const bool hardware_keyboard = [GCKeyboard coalescedKeyboard] != nil;
  key_input_view.accessoryView = hardware_keyboard ? nil : key_input_bar;
  if (key_input_view.isFirstResponder) {
    [key_input_view reloadInputViews];
  }
}

/* Text being composed is typed before the key, except Cancel (Escape) drops it. */
- (void)handleKeyInputBarKey:(UIBarButtonItem *)item
{
  if (item.tag == GHOST_kKeyEsc) {
    [key_input_view cancelComposition];
  }
  else {
    [key_input_view commitComposition];
  }
  [self keyInputPushKey:GHOST_TKey(item.tag) utf8:nullptr];
}

/* Cut, copy and paste as Ctrl+X, Ctrl+C and Ctrl+V, which text buttons and every editor taking
 * key input map. */
- (void)handleKeyInputBarControlKey:(UIBarButtonItem *)item
{
  [key_input_view commitComposition];
  [self keyInputMoveCursorToTarget];
  [self keyInputPushKeyEvent:GHOST_kEventKeyDown key:GHOST_kKeyLeftControl utf8:nullptr];
  [self keyInputPushKeyEvent:GHOST_kEventKeyDown key:GHOST_TKey(item.tag) utf8:nullptr];
  [self keyInputPushKeyEvent:GHOST_kEventKeyUp key:GHOST_TKey(item.tag) utf8:nullptr];
  [self keyInputPushKeyEvent:GHOST_kEventKeyUp key:GHOST_kKeyLeftControl utf8:nullptr];
}

/* Key events go to the region under the cursor, which may have moved to another editor since the
 * tap that requested key input, so move it back. A text button being edited takes key events
 * wherever the cursor is. */
- (void)keyInputMoveCursorToTarget
{
  if (key_input_request != KeyInputRequest::Editor) {
    return;
  }
  system->pushEvent(std::make_unique<GHOST_EventCursor>(system->getMilliSeconds(),
                                                        GHOST_kEventCursorMove,
                                                        window,
                                                        key_input_location.x,
                                                        key_input_location.y,
                                                        tablet_data));
}

- (void)keyInputPushKeyEvent:(GHOST_TEventType)type key:(GHOST_TKey)key utf8:(const char *)utf8_buf
{
  system->pushEvent(std::make_unique<GHOST_EventKey>(
      system->getMilliSeconds(), type, window, key, false, utf8_buf));
}

- (void)keyInputPushKey:(GHOST_TKey)key utf8:(const char *)utf8_buf
{
  [self keyInputMoveCursorToTarget];
  [self keyInputPushKeyEvent:GHOST_kEventKeyDown key:key utf8:utf8_buf];
  [self keyInputPushKeyEvent:GHOST_kEventKeyUp key:key utf8:nullptr];
}

- (void)keyInputInsertText:(NSString *)text
{
  /* Each key event holds one code point, UIKit may insert several at once. */
  for (const char *utf8 = text.UTF8String; utf8 && *utf8;) {
    const uchar lead = uchar(*utf8);
    const int utf8_size = (lead < 0x80) ? 1 : (lead < 0xE0) ? 2 : (lead < 0xF0) ? 3 : 4;

    /* The on-screen keyboard's Return and Tab keys arrive as text, send them as keys. */
    if (ELEM(*utf8, '\n', '\r')) {
      [self keyInputPushKey:GHOST_kKeyEnter utf8:nullptr];
    }
    else if (*utf8 == '\t') {
      [self keyInputPushKey:GHOST_kKeyTab utf8:nullptr];
    }
    else {
      /* The key is unknown so that text never activates a key-map item for an actual key. */
      char utf8_buf[sizeof(GHOST_TEventKeyData::utf8_buf)] = {0};
      memcpy(utf8_buf, utf8, utf8_size);
      [self keyInputPushKey:GHOST_kKeyUnknown utf8:utf8_buf];
    }

    utf8 += utf8_size;
  }
}

- (void)handlePresses:(NSSet<UIPress *> *)presses
{
  /* Detached from its freed window, see #detachWindowIOS. */
  if (!system) {
    return;
  }
  for (UIPress *press in presses) {
    system->handleKeyEvent(press);
  }
}

- (void)setKeyInputCaretBottom:(CGFloat)bottom height:(CGFloat)height
{
  /* Text buttons also report a position for an IME window, theirs comes from
   * #popupOnScreenKeyboard instead. */
  if (key_input_request != KeyInputRequest::Editor) {
    return;
  }

  const CGFloat scale = window->getWindowScaleFactor();
  key_input_target = KeyInputTarget{(bottom - height) / scale, bottom / scale};

  [self updateViewShift];
}

/* Slide the view up to keep the edited text above the keyboard. The view isn't made smaller
 * instead because that resizes the areas of the screen, which doesn't restore their exact layout
 * afterwards. */
- (void)updateViewShift
{
  UIView *view = window->getView();
  const CGFloat view_shift = -view.transform.ty;
  CGFloat shift = 0.0f;

  if (key_input_view.isFirstResponder && keyboard_overlap > 0.0f) {
    /* Keep the current shift until the target is known. */
    shift = view_shift;

    /* Only move when needed, so the view doesn't follow every line while typing. The top is
     * checked last so it stays visible when the target doesn't fit. */
    const CGFloat margin = 8.0f;
    if (key_input_target) {
      const CGFloat visible_bottom = self.bounds.size.height - keyboard_overlap - margin;
      if (key_input_target->bottom - shift > visible_bottom) {
        shift = key_input_target->bottom - visible_bottom;
      }
      if (key_input_target->top < shift) {
        shift = key_input_target->top;
      }
    }
    /* The margin lets text at the bottom of the window clear the keyboard too. */
    shift = MAX(0.0f, MIN(shift, keyboard_overlap + margin));
  }

  if (shift == view_shift) {
    return;
  }

  [UIView animateWithDuration:0.2f
                   animations:^{
                     view.transform = CGAffineTransformMakeTranslation(0.0f, -shift);
                   }];
}

@end

@interface GHOST_IOSViewController : UIViewController <UIDocumentPickerDelegate>

- (nonnull instancetype)initWithMetalKitView:(nonnull MTKView *)mtkView;

@end

@implementation GHOST_IOSViewController
{
  MTKView *_view;
  GHOST_IOSMetalRenderer *_renderer;
  GHOST_WindowIOS *_pickerRequestingWindow;
}

- (nonnull instancetype)initWithMetalKitView:(nonnull MTKView *)mtkView
{
  _view = mtkView;
  _view.multipleTouchEnabled = YES;
  self = [super init];
  self.view = (UIView *)mtkView;

  return self;
}

- (void)viewDidLoad
{
  [super viewDidLoad];
  _view = (MTKView *)self.view;
  _view.enableSetNeedsDisplay = NO;
  _view.device = MTLCreateSystemDefaultDevice();
  _view.clearColor = MTLClearColorMake(0, 0, 0, 1.0);
  _view.paused = NO;
  _view.colorPixelFormat = MTLPixelFormatBGRA8Unorm;
  _view.autoResizeDrawable = YES;
  _view.contentMode = UIViewContentModeScaleToFill;
  _view.contentScaleFactor = [[UIScreen mainScreen] scale];
  /* Set the refresh rate to the screen's maximum. There may be some value in capping
   * this value to preserve battery life (60fps seems to work well). */
  _view.preferredFramesPerSecond = [UIScreen mainScreen].maximumFramesPerSecond;
  _renderer = [[GHOST_IOSMetalRenderer alloc] initWithMetalKitView:_view];
  if (!_renderer) {
    NSLog(@"Renderer initialization failed");
    return;
  }

  [_renderer mtkView:_view drawableSizeWillChange:_view.drawableSize];

  _view.delegate = _renderer;
}

- (void)handleGesture:(UIGestureRecognizer *)gestureRecognizer
{
}

- (BOOL)prefersHomeIndicatorAutoHidden
{
  /* Make the Home Indicator (the bottom-center white navigation bar) auto-hide when possible. */
  return YES;
}

- (void)presentFolderPickerForWindow:(GHOST_WindowIOS *)window
{
  _pickerRequestingWindow = window;
  UIDocumentPickerViewController *picker = [[[UIDocumentPickerViewController alloc]
      initForOpeningContentTypes:@[ UTTypeFolder ]] autorelease];
  picker.delegate = self;
  picker.allowsMultipleSelection = NO; /* one folder per pick. */
  [self presentViewController:picker animated:YES completion:nil];
}

- (void)documentPicker:(UIDocumentPickerViewController *)controller
    didPickDocumentsAtURLs:(NSArray<NSURL *> *)urls
{
  NSURL *folderURL = urls.firstObject;
  if (!folderURL) {
    [self dismissPicker];
    return;
  }

  if (![folderURL startAccessingSecurityScopedResource]) {
    NSLog(@"GHOST_IOSViewController: failed to start security scope on pick");
    [self dismissPicker];
    return;
  }

  /* UTTypeFolder restricts the picker's browsing UI, but it isn't reliably enforced by every
   * file provider (e.g. the Recents tab can bypass it) - verify it's actually a folder. */
  BOOL is_directory = NO;
  BOOL exists = [[NSFileManager defaultManager] fileExistsAtPath:folderURL.path
                                                     isDirectory:&is_directory];
  if (!exists || !is_directory) {
    NSLog(@"GHOST_IOSViewController: picked item is not a folder, ignoring");
    [folderURL stopAccessingSecurityScopedResource];
    [self dismissPicker];
    return;
  }

  GHOST_SystemIOS *system = static_cast<GHOST_SystemIOS *>(GHOST_ISystem::getSystem());
  system->saveFolderBookmark((void *)folderURL, folderURL.path.UTF8String);
  [self dismissPicker];
}

- (void)documentPickerWasCancelled:(UIDocumentPickerViewController *)controller
{
  [self dismissPicker];
}

- (void)dismissPicker
{
  _pickerRequestingWindow = nil;
  [self dismissViewControllerAnimated:YES completion:nil];
}

@end

GHOST_WindowIOS::GHOST_WindowIOS(GHOST_SystemIOS *system_ios,
                                 const char *title,
                                 int32_t left,
                                 int32_t bottom,
                                 uint32_t width,
                                 uint32_t height,
                                 GHOST_TWindowState state,
                                 GHOST_TDrawingContextType type,
                                 const GHOST_ContextParams &context_params,
                                 bool /*is_dialog*/,
                                 GHOST_WindowIOS *parent_window)
    : GHOST_Window(width, height, state, context_params, false), metal_view_(nil)
{
  full_screen_ = false;
  system_ios_ = system_ios;
  /* Parent window will be the window that focus is returned to upon close. */
  parent_window_ = parent_window;
  window_title_ = nullptr;

  /* Create MTKView. */
  metal_view_ = [[MTKView alloc] initWithFrame:CGRectMake(left, bottom, width, height)];
  [metal_view_ retain];
  GHOST_ASSERT(metal_view_, "metalview not valid");

  /* Create view controller. */
  UIApplication *app = [UIApplication sharedApplication];
  GHOST_ASSERT(app, "App not valid");
  id<UIApplicationDelegate> app_delegate = [app delegate];
  GHOST_ASSERT(app_delegate, "App not valid");
  UIScene *scene = app.connectedScenes.anyObject;
  GHOST_ASSERT(scene, "ERROR: Connected scenes list is empty! iOS hasn't created a scene yet.");
  id<UISceneDelegate> scene_delegate = [scene delegate];
  GHOST_ASSERT(scene_delegate, "Scene delegate not valid");

  GHOSTUIWindow *ghost_rootWindow = nullptr;

  if (full_screen_) {
    /* Init window at native res. */
    ghost_rootWindow = [[GHOSTUIWindow alloc] initWithWindowScene:(UIWindowScene *)scene];
    [ghost_rootWindow retain];
    /* Ensure fullscreen. */
    CGRect rect = ghost_rootWindow.windowScene.screen.bounds;
    rootWindow.frame = rect;
  }
  else {
    /* Init window at specified size. */
    ghost_rootWindow = [[GHOSTUIWindow alloc]
        initWithFrame:CGRectMake(left, bottom, width, height)];
    ghost_rootWindow.windowScene = (UIWindowScene *)scene;
    [ghost_rootWindow retain];
    [ghost_rootWindow setClipsToBounds:YES];
  }

  rootWindow = (UIWindow *)ghost_rootWindow;

  [ghost_rootWindow setSystemAndWindowIOS:system_ios_ windowIOS:this];
  rootWindow.windowLevel = UIWindowLevelAlert;

  GHOST_ASSERT(rootWindow, "UIWindow not valid");
  uiview_controller_ = [[[GHOST_IOSViewController alloc] initWithMetalKitView:metal_view_] retain];
  [uiview_controller_ viewDidLoad];
  GHOST_ASSERT(uiview_controller_, "UIViewController not valid");

  /* Set presentation style depending on whether main window, dialog or temporary window. */
  if (full_screen_) {
    /* Initial window has no parent and is always fullscreen. */
    uiview_controller_.modalPresentationStyle = UIModalPresentationFullScreen;
  }
  else {
    /* Initial window has no parent and is always fullscreen. */
    uiview_controller_.modalPresentationStyle = UIModalPresentationPageSheet;
  }
  rootWindow.rootViewController = uiview_controller_;

  [(id)scene_delegate setWindow:rootWindow];

  /* Create UIView */
  GHOST_ASSERT(width > 0 && height > 0, "invalid wh");
  uiview_ = uiview_controller_.view;
  GHOST_ASSERT(uiview_, "uiview not valid");

  /* Initialize Metal device. */
  metal_view_.device = MTLCreateSystemDefaultDevice();

  /* Enable HDR/EDR Support. */
  CAMetalLayer *metalLayer = (CAMetalLayer *)metal_view_.layer;
  metalLayer.wantsExtendedDynamicRangeContent = YES;
  metalLayer.pixelFormat = MTLPixelFormatRGBA16Float;
  CGColorSpaceRef colorspace = CGColorSpaceCreateWithName(kCGColorSpaceExtendedSRGB);
  metalLayer.colorspace = colorspace;
  CGColorSpaceRelease(colorspace);

  setDrawingContextType(type);
  updateDrawingContext();
  activateDrawingContext();

  setTitle(title);

  /* Gesture recognizers. */
  [ghost_rootWindow registerGestureRecognizers];

  deferred_swap_buffers_count = 0;

  /* Deactive the parent (if it exists) and activate this one. */
  if (parent_window_) {
    parent_window_->requestToDeactivateWindow();
  }

  /* Make it the key window if there is no other window.
   * (Otherwise there will never be a call to drawInMTKView) */
  if (!system_ios_->current_active_window_) {
    request_to_make_active_ = true;
    makeKeyWindow();
  }
  /* Activate this window at the end of the next draw loop. */
  else {
    requestToActivateWindow();
  }
}

GHOST_WindowIOS::~GHOST_WindowIOS()
{
  NSAutoreleasePool *pool = [[NSAutoreleasePool alloc] init];

  [(GHOSTUIWindow *)rootWindow detachWindowIOS];

  releaseNativeHandles();

  /* Restore application control and display to parent window. */
  if (parent_window_) {
    parent_window_->requestToActivateWindow();
    parent_window_ = nil;
  }

  requestToDeactivateWindow();
  /* We have no choice but to resign, however this seems like it might cause issues. */
  if (system_ios_->current_active_window_ == this) {
    IOS_WINDOW_LOG(@"~GHOST_WindowIOS(): Warning, deactivating the active window %p?", this);
    resignKeyWindow();
  }

  if (metal_view_) {
    metal_view_.delegate = nil;
    [metal_view_ release];
    metal_view_ = nil;
  }
  if (uiview_) {
    [uiview_ release];
    uiview_ = nil;
  }

  /* Release window. */
  if (rootWindow) {
    [rootWindow release];
    rootWindow = nil;
  }
  if (uiview_controller_) {
    [uiview_controller_ release];
    uiview_controller_ = nil;
  }

  if (window_title_) {
    free(window_title_);
    window_title_ = nullptr;
  }

  [pool drain];
}

#pragma mark accessors

bool GHOST_WindowIOS::getValid() const
{
  MTKView *view = metal_view_;
  return GHOST_Window::getValid() && uiview_ != NULL && view != NULL;
}

void *GHOST_WindowIOS::getOSWindow() const
{
  return (void *)uiview_;
}

GHOST_TSuccess GHOST_WindowIOS::swapBufferRelease()
{
  deferred_swap_buffers_count++;
  return GHOST_kSuccess;
}

void GHOST_WindowIOS::flushDeferredSwapBuffers()
{
  if (deferred_swap_buffers_count) {

    /* These two messages should be made asserts when we've fixed all the issues. */
    if (!getValid()) {
      IOS_WINDOW_LOG(@"Ignoring swap (invalid) con(%p) (win=%p)", getContext(), this);
      return;
    }

    if (!is_active_window_) {
      IOS_WINDOW_LOG(@"Ignoring swap (not active window) con(%p) (win=%p)", getContext(), this);
      return;
    }

    IOS_WINDOW_LOG(@"Swapping (ui_View)%p (mtkView)%p con(%p) (win=%p) (sc=%d)",
                   uiview_,
                   metal_view_,
                   getContext(),
                   this,
                   deferred_swap_buffers_count);

    GHOST_ContextIOS *context = reinterpret_cast<GHOST_ContextIOS *>(getContext());
    context->swapBufferRelease();
    deferred_swap_buffers_count = 0;
  }
}

void GHOST_WindowIOS::beginFrame()
{
  GHOSTUIWindow *ui_window = (GHOSTUIWindow *)rootWindow;
  [ui_window beginFrame];
}

void GHOST_WindowIOS::endFrame()
{
  GHOSTUIWindow *ui_window = (GHOSTUIWindow *)rootWindow;
  [ui_window endFrame];
}

void GHOST_WindowIOS::setTitle(const char *title)
{
  if (window_title_) {
    free(window_title_);
    window_title_ = nullptr;
  }
  window_title_ = (char *)malloc(strlen(title) + 1);
  if (!window_title_) {
    GHOST_ASSERT(getValid(), "GHOST_WindowIOS::setTitle(): Failed to alloc mem for window title");
  }
  strcpy(window_title_, title);
  NSString *window_title = [NSString stringWithCString:title encoding:NSUTF8StringEncoding];
  uiview_controller_.title = window_title;
}

std::string GHOST_WindowIOS::getTitle() const
{
  return window_title_;
}

void GHOST_WindowIOS::needsDisplayUpdate()
{
  [uiview_ setNeedsDisplay];
}

void GHOST_WindowIOS::getWindowBounds(GHOST_Rect &bounds) const
{
  GHOST_ASSERT(getValid(), "GHOST_WindowIOS::getWindowBounds(): window invalid");

  CGRect screenRect = rootWindow.frame;
  CGFloat scale = metal_view_.contentScaleFactor;
  CGFloat screenWidth = screenRect.size.width * scale;
  CGFloat screenHeight = screenRect.size.height * scale;

  bounds.b_ = screenHeight;
  bounds.l_ = rootWindow.frame.origin.x;
  bounds.r_ = screenWidth;
  bounds.t_ = rootWindow.frame.origin.y;
}

void GHOST_WindowIOS::getClientBounds(GHOST_Rect &bounds) const
{
  GHOST_ASSERT(getValid(), "GHOST_WindowIOS::getWindowBounds(): window invalid");

  CGRect screenRect = rootWindow.frame;
  CGFloat scale = metal_view_.contentScaleFactor;
  CGFloat screenWidth = screenRect.size.width * scale;
  CGFloat screenHeight = screenRect.size.height * scale;

  bounds.b_ = screenHeight;
  bounds.l_ = 0;
  bounds.r_ = screenWidth;
  bounds.t_ = 0;
}

GHOST_TSuccess GHOST_WindowIOS::setClientWidth(uint32_t /*width*/)
{
  /* Ignore on iOS fow now. */
  return GHOST_kSuccess;
}

GHOST_TSuccess GHOST_WindowIOS::setClientHeight(uint32_t /*height*/)
{
  /* Ignore on iOS fow now. */
  return GHOST_kSuccess;
}

GHOST_TSuccess GHOST_WindowIOS::setClientSize(uint32_t /*width*/, uint32_t /*height*/)
{
  /* Ignore on iOS fow now. */
  return GHOST_kSuccess;
}

GHOST_TWindowState GHOST_WindowIOS::getState() const
{
  /* TODO: Implement. */
  return GHOST_kWindowStateNormal;
}

void GHOST_WindowIOS::screenToClient(int32_t inX, int32_t inY, int32_t &outX, int32_t &outY) const
{
  /* Pass through for fullscreen windows.
   * TODO: Support coordinate mapping for sized windows. */
  outX = inX;
  outY = inY;
}

void GHOST_WindowIOS::clientToScreen(int32_t inX, int32_t inY, int32_t &outX, int32_t &outY) const
{
  /* Pass through for fullscreen windows.
   * TODO: Support coordinate mapping for sized windows. */
  outX = inX;
  outY = inY;
}

void GHOST_WindowIOS::screenToClientIntern(int32_t inX,
                                           int32_t inY,
                                           int32_t &outX,
                                           int32_t &outY) const
{
  /* Pass through for fullscreen windows.
   * TODO: Support coordinate mapping for sized windows. */
  outX = inX;
  outY = inY;
}

void GHOST_WindowIOS::clientToScreenIntern(int32_t inX,
                                           int32_t inY,
                                           int32_t &outX,
                                           int32_t &outY) const
{
  /* Pass through for fullscreen windows.
   * TODO: Support coordinate mapping for sized windows. */
  outX = inX;
  outY = inY;
}

/* called for event, when window leaves monitor to another */
void GHOST_WindowIOS::setNativePixelSize(void) {}

/**
 * \note Fullscreen switch is not actual fullscreen with display capture.
 * As this capture removes all OS X window manager features.
 *
 * Instead, the menu bar and the dock are hidden, and the window is made border-less and
 * enlarged. Thus, process switch, exposé, spaces, ... still work in fullscreen mode
 */
GHOST_TSuccess GHOST_WindowIOS::setState(GHOST_TWindowState /*state*/)
{
  // Ignore on iOS?
  return GHOST_kSuccess;
}

GHOST_TSuccess GHOST_WindowIOS::setModifiedState(bool isUnsavedChanges)
{
  NSAutoreleasePool *pool = [[NSAutoreleasePool alloc] init];

  [pool drain];
  return GHOST_Window::setModifiedState(isUnsavedChanges);
}

GHOST_TSuccess GHOST_WindowIOS::setOrder(GHOST_TWindowOrder /*order*/)
{
  /* TODO: Support or deprecate for iOS */
  NSAutoreleasePool *pool = [[NSAutoreleasePool alloc] init];

  GHOST_ASSERT(getValid(), "GHOST_WindowIOS::setOrder(): window invalid");

  [pool drain];
  return GHOST_kSuccess;
}

#pragma mark Drawing context

GHOST_Context *GHOST_WindowIOS::newDrawingContext(GHOST_TDrawingContextType type)
{

  if (type == GHOST_kDrawingContextTypeMetal) {

    GHOST_Context *context = new GHOST_ContextIOS(want_context_params_, uiview_, metal_view_);

    if (context->initializeDrawingContext())
      return context;
    else
      delete context;
  }

  return NULL;
}

#pragma mark invalidate

GHOST_TSuccess GHOST_WindowIOS::invalidate()
{
  GHOST_ASSERT(getValid(), "GHOST_WindowIOS::invalidate(): window invalid");
  NSAutoreleasePool *pool = [[NSAutoreleasePool alloc] init];
  [pool drain];
  return GHOST_kSuccess;
}

#pragma mark Progress bar

GHOST_TSuccess GHOST_WindowIOS::setProgressBar(float /*progress*/)
{
  return GHOST_kSuccess;
}

static void postNotification() {}

GHOST_TSuccess GHOST_WindowIOS::endProgressBar()
{
  return GHOST_kSuccess;
}

#pragma mark Cursor handling

void GHOST_WindowIOS::loadCursor(bool /*visible*/, GHOST_TStandardCursor /*shape*/) const {}

bool GHOST_WindowIOS::isDialog() const
{
  return is_dialog_;
}

GHOST_TSuccess GHOST_WindowIOS::setWindowCursorVisibility(bool /*visible*/)
{
  return GHOST_kSuccess;
}

GHOST_TSuccess GHOST_WindowIOS::setWindowCursorGrab(GHOST_TGrabCursorMode /*mode*/)
{
  return GHOST_kSuccess;
}

GHOST_TSuccess GHOST_WindowIOS::setWindowCursorShape(GHOST_TStandardCursor /*shape*/)
{
  return GHOST_kSuccess;
}

GHOST_TSuccess GHOST_WindowIOS::hasCursorShape(GHOST_TStandardCursor /*shape*/)
{
  return GHOST_kSuccess;
}

/** Reverse the bits in a uint16_t */
static uint16_t uns16ReverseBits(uint16_t shrt)
{
  shrt = ((shrt >> 1) & 0x5555) | ((shrt << 1) & 0xAAAA);
  shrt = ((shrt >> 2) & 0x3333) | ((shrt << 2) & 0xCCCC);
  shrt = ((shrt >> 4) & 0x0F0F) | ((shrt << 4) & 0xF0F0);
  shrt = ((shrt >> 8) & 0x00FF) | ((shrt << 8) & 0xFF00);
  return shrt;
}

GHOST_TSuccess GHOST_WindowIOS::setWindowCustomCursorShape(const uint8_t * /*bitmap*/,
                                                           const uint8_t * /*mask*/,
                                                           const int /*size*/[2],
                                                           const int /*hot_spot*/[2],
                                                           bool /*canInvertColor*/)
{
  /* Passthrough for iOS. */
  return GHOST_kSuccess;
}

uint16_t GHOST_WindowIOS::getDPIHint()
{
  return 288;
}

GHOST_TSuccess GHOST_WindowIOS::applyWindowDecorationStyle()
{
  /* iOS has no title-bar. Color the window behind the view instead, which shows below the view
   * while it's slid up above the on-screen keyboard (see #updateViewShift). */
  if (window_decoration_style_flags_ & GHOST_kDecorationColoredTitleBar) {
    const float *color = window_decoration_style_settings_.colored_titlebar_bg_color;
    rootWindow.backgroundColor = [UIColor colorWithRed:color[0]
                                                 green:color[1]
                                                  blue:color[2]
                                                 alpha:1.0];
  }
  return GHOST_kSuccess;
}

GHOST_TSuccess GHOST_WindowIOS::popupOnScreenKeyboard(
    const GHOST_KeyboardProperties &keyboard_properties)
{
  GHOSTUIWindow *ghost_rootWindow = (GHOSTUIWindow *)rootWindow;
  return [ghost_rootWindow popupOnScreenKeyboard:keyboard_properties];
}

GHOST_TSuccess GHOST_WindowIOS::hideOnScreenKeyboard()
{
  GHOSTUIWindow *ghost_rootWindow = (GHOSTUIWindow *)rootWindow;
  return [ghost_rootWindow hideOnScreenKeyboard];
}

GHOST_TSuccess GHOST_WindowIOS::setOnScreenKeyInput(bool active, int32_t x, int32_t y)
{
  GHOSTUIWindow *ghost_rootWindow = (GHOSTUIWindow *)rootWindow;
  return [ghost_rootWindow setOnScreenKeyInput:active x:x y:y];
}

void GHOST_WindowIOS::presentFolderPicker()
{
  [(GHOST_IOSViewController *)uiview_controller_ presentFolderPickerForWindow:this];
}

const GHOST_TabletData GHOST_WindowIOS::getTabletData()
{
  GHOSTUIWindow *ghost_rootWindow = (GHOSTUIWindow *)rootWindow;
  return [ghost_rootWindow getTabletData];
}

/* This is the size of the window pre-scaled */
CGSize GHOST_WindowIOS::getLogicalWindowSize()
{
  return metal_view_.frame.size;
}

/* This is the size of the window post-scaled */
CGSize GHOST_WindowIOS::getNativeWindowSize()
{
  return metal_view_.drawableSize;
}

float GHOST_WindowIOS::getWindowScaleFactor()
{
  return metal_view_.contentScaleFactor;
}

/* Indicate that we want this window to be the next active one. */
void GHOST_WindowIOS::requestToActivateWindow()
{
  /* Check we're not already active. */
  if (system_ios_->current_active_window_ != this) {
    /* Replace any outstanding requests. */
    if (system_ios_->next_active_window_) {
      system_ios_->next_active_window_->requestToDeactivateWindow();
    }
    request_to_make_active_ = true;
    system_ios_->next_active_window_ = this;
  }
}

void GHOST_WindowIOS::requestToDeactivateWindow()
{
  if (system_ios_->next_active_window_ == this) {
    IOS_WINDOW_LOG(@"requestToDeactivateWindow(): Has something gone wrong? %p", this);
    system_ios_->next_active_window_ = nullptr;
  }
  request_to_make_active_ = false;
}

bool GHOST_WindowIOS::makeKeyWindow()
{
  if (!getValid()) {
    IOS_WINDOW_LOG(@"Failed to activate (invalid) con(%p) (win=%p)", getContext(), this);
    return false;
  }

  GHOST_ContextIOS *context = reinterpret_cast<GHOST_ContextIOS *>(getContext());
  GHOST_ASSERT(rootWindow != nil, "GHOST_WindowIOS::makeKeyWindow() root window required");
  GHOST_ASSERT(context != nullptr, "GHOST_WindowIOS::makeKeyWindow() context required");
  GHOST_ASSERT(request_to_make_active_,
               "GHOST_WindowIOS::makeKeyWindow() must request activation first");

  /* Make window primary visible window. */
  [rootWindow makeKeyAndVisible];
  /* Enable the drawInMTKView() calls for this window. */
  metal_view_.paused = NO;

  IOS_WINDOW_LOG(@"Key Window: (ui_View)%p (mtkView)%p con(%p) (win=%p)",
                 uiview_,
                 metal_view_,
                 getContext(),
                 this);

  system_ios_->current_active_window_ = this;
  is_active_window_ = true;
  request_to_make_active_ = false;
  return true;
}

void GHOST_WindowIOS::resignKeyWindow()
{
  GHOST_ASSERT(system_ios_->current_active_window_ == this,
               "GHOST_WindowIOS::resignKeyWindow(): Can only resign current active window");
  GHOST_ASSERT(is_active_window_,
               "GHOST_WindowIOS::resignKeyWindow(): Can't resign non active window");
  GHOST_ASSERT(!request_to_make_active_,
               "GHOST_WindowIOS::resignKeyWindow(): activation request outstanding");

  /* Disable the drawInMTKView() calls for this window. */
  metal_view_.paused = YES;
  /* Wait until any outstanding presents in flight are done. */
  while (uiview_controller_.beingPresented) {
  }
  IOS_WINDOW_LOG(@"Resigning Key Window: (ui_View)%p (mtkView)%p con(%p) (win=%p)",
                 uiview_,
                 metal_view_,
                 getContext(),
                 this);
  is_active_window_ = false;
  system_ios_->current_active_window_ = nullptr;
}

CGPoint GHOST_WindowIOS::scalePointToWindow(CGPoint &point)
{
  CGPoint scaled_point;
  scaled_point.x = point.x * getWindowScaleFactor();
  scaled_point.y = point.y * getWindowScaleFactor();
  return scaled_point;
}

#ifdef WITH_INPUT_IME
void GHOST_WindowIOS::beginIME(
    int32_t /*x*/, int32_t y, int32_t /*w*/, int32_t h, bool /*completed*/)
{
  /* No composition on iOS, the position is only used to keep the caret above the keyboard. */
  GHOSTUIWindow *ghost_rootWindow = (GHOSTUIWindow *)rootWindow;
  [ghost_rootWindow setKeyInputCaretBottom:y height:h];
}

void GHOST_WindowIOS::endIME()
{
  /* Nothing to do: the WM hides the keyboard with #setOnScreenKeyInput once the region stops
   * accepting text. */
}
#endif /* WITH_INPUT_IME */
