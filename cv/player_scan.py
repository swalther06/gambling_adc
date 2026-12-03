

import time
import cv2
from enum import Enum, auto
from picamera2 import Picamera2
import mediapipe as mp

import comms

WIDTH, HEIGHT = 640, 480
SCREEN_CENTER = WIDTH/2
CENTER_MARGIN = 0.10
CONFIRM_MARGIN = 0.20

# turn speed while centering: slow near center, fast when the face is at least
# FAST_THRESHOLD (fraction of frame width) from center. The values are the XMC's
# speed levels 0-3 (index into TRACK_STEP_DELAYS_MS in fsm.h)
SPEED_SLOW = 0
SPEED_FAST = 3
FAST_THRESHOLD = 0.20

FRAMES_HELD_THRESH = 5
CONFIRM_TIMEOUT = 2 # seconds

# state machine for player scan
class State(Enum):
    IDLE = auto()
    SEARCH = auto() # looking for face
    CENTER = auto() # send signals to MCU to center camera on face
    CONFIRM = auto() # wait for thumbs up to authenticate
    WAIT = auto() # report person as player or skip
    LOWPOWER = auto()
    
state = State.LOWPOWER


# returns valid face closest to screen center 
def next_target(faces, direction):
    # clockwise, so faces should be right of center
    aheads = []
    if direction == comms.DIRECTION_CW:
        aheads = [i.keypoints[2].x - 0.5 if i.keypoints[2].x > 0.5 else 1 for i in faces]
        
    # otherwise counterclockwise, so faces should be left of center
    else:
        aheads = [0.5 - i.keypoints[2].x if i.keypoints[2].x < 0.5 else 1 for i in faces]
    
    # return None if there is no valid face
    if aheads:
        m = min(aheads)
        if m == 1:
            return None
        
        i = aheads.index(m)
        return faces[i]
    
    return None


def find_target(faces, target_x):
    deltas = [abs(i.keypoints[2].x - target_x) for i in faces]

    if not deltas:
        return None

    i = deltas.index(min(deltas))
    return faces[i]


# turn speed for a face this far from screen center
def speed_level(offset):
    return SPEED_FAST if offset >= FAST_THRESHOLD else SPEED_SLOW



# camera config
cam = Picamera2()
config = cam.create_preview_configuration(main={"size": (WIDTH, HEIGHT), "format": "BGR888"})
cam.configure(config)

# mediapipe ML
BaseOptions = mp.tasks.BaseOptions

# face detection
FaceDetector = mp.tasks.vision.FaceDetector
FaceDetectorOptions = mp.tasks.vision.FaceDetectorOptions
VisionRunningMode = mp.tasks.vision.RunningMode

fd_options = FaceDetectorOptions(
    base_options=BaseOptions(model_asset_path="/home/swalther06/Documents/blaze_face_short_range.tflite"),
    running_mode=VisionRunningMode.VIDEO,
    min_detection_confidence=0.4,
)

# gesture recognition
GestureRecognizer = mp.tasks.vision.GestureRecognizer
GestureRecognizerOptions = mp.tasks.vision.GestureRecognizerOptions
VisionRunningMode = mp.tasks.vision.RunningMode
ClassifierOptions = mp.tasks.components.processors.ClassifierOptions

gr_options = GestureRecognizerOptions(
    base_options=BaseOptions(model_asset_path="/home/swalther06/Documents/gesture_recognizer.task"),
    running_mode=VisionRunningMode.VIDEO,
    num_hands=2,
    canned_gesture_classifier_options=ClassifierOptions(
        category_allowlist=["Thumb_Up"], # only detect thumbs up
        score_threshold=0.6,
    )
)


# values held throughout execution
frames_w_thumbs_up = 0
frames_w_target_centered = 0
frames_w_target = 0
frames_w_no_target = 0
person_center = 0
confirm_start = 0
closest_person_x = 0
person_type = ""

# declare start time (for frame of video)
start = time.monotonic()

# uart comms
link = comms.xmc_link()

with FaceDetector.create_from_options(fd_options) as fd, GestureRecognizer.create_from_options(gr_options) as gr:
    while True:
        # read inputs
        direction, reset, enable = link.uart_read_inputs()

        #set outputs low at start of loop
        move = comms.MOVE_NONE
        speed = 0
        player = 0
        skip = 0

        # when not in low-power state
        if state != State.LOWPOWER:
            # go into low power state on a low enable signal
            if enable == 0: 
                cam.stop()
                state = State.LOWPOWER
                frames_w_thumbs_up = 0
                frames_w_target_centered = 0
                frames_w_target = 0
                frames_w_no_target = 0
                person_center = 0
                closest_person_x = 0
                person_type = ""

            # otherwise 
            else:
                # read camera image
                frame = cam.capture_array()
                #rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

                # use mediapipe to extract an array of face keypoints
                # (gesture recognition only runs in CONFIRM, to keep the frame rate up)
                #mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
                mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=frame)
                timestamp_ms = int((time.monotonic() - start) * 1000)
                fd_result = fd.detect_for_video(mp_image, timestamp_ms)

        match state:
            # hold values low on idle, exit on "start" input
            case State.LOWPOWER:
                if enable == 1:
                    cam.start()
                    state = State.IDLE
                    
                else:
                    time.sleep(0.2)

            # don't do anything, but still keep processing
            case State.IDLE:
                if reset == 0:
                    state = State.SEARCH
                
            # if face detection sees a face, go into centering phase
            case State.SEARCH:
                closest_face = next_target(fd_result.detections, direction)
                
                if closest_face is not None:
                    # move = comms.MOVE_CENTER # stop moving while confirming face
                    frames_w_target += 1
                    
                    if frames_w_target > FRAMES_HELD_THRESH:
                        frames_w_target = 0
                        closest_person_x = closest_face.keypoints[2].x
                        state = State.CENTER
                
                
            # camera hones toward closest person to the left/right of center (direction dependent)
            case State.CENTER:
                # find closest target determined in search phase
                target_face = find_target(fd_result.detections, closest_person_x)
                
                # if nobody is there, go back to search phase
                if target_face is None:
                    frames_w_no_target += 1
                    
                    if frames_w_no_target > FRAMES_HELD_THRESH:
                        frames_w_no_target = 0
                        state = State.SEARCH
                
                else:
                    # center of target person
                    person_center = target_face.keypoints[2].x
                    closest_person_x = person_center
                        
                    # tell MCU which way to turn, faster the farther off center
                    offset = person_center - 0.5
                    if offset < -CENTER_MARGIN:
                        move = comms.MOVE_LEFT
                        speed = speed_level(-offset)

                    elif offset > CENTER_MARGIN:
                        move = comms.MOVE_RIGHT
                        speed = speed_level(offset)

                    else:
                        # start timer for authentication
                        confirm_start = time.monotonic()
                        move = comms.MOVE_CENTER
                        frames_w_target_centered += 1
                
                    if frames_w_target_centered > FRAMES_HELD_THRESH:
                        state = State.CONFIRM
                
                
            # scan for nearby thumbs, and if a thumb is held for long enough then they're a player
            # otherwise if the timer runs past a set time then they're not a player
            case State.CONFIRM:
                move = comms.MOVE_CENTER
                # scan for thumbs
                gr_result = gr.recognize_for_video(mp_image, timestamp_ms)
                for gesture, hand in zip(gr_result.gestures, gr_result.hand_landmarks):
                    if gesture and gesture[0].category_name == "Thumb_Up":
                        thumb = hand[4]
                        
                        # record a thumb whose x value is within the margin
                        if abs(person_center - thumb.x) < CONFIRM_MARGIN:
                            frames_w_thumbs_up += 1
                            break
                    
                # transition if thumb is held close to nose (horizontally) long enough
                if frames_w_thumbs_up > FRAMES_HELD_THRESH:
                    person_type = "PLAYER"
                    state = State.WAIT
                
                # bystander on timeout
                elif time.monotonic() - confirm_start > CONFIRM_TIMEOUT:
                    person_type = "BYSTANDER"
                    state = State.WAIT


            # report player
            case State.WAIT:
                if person_type == "PLAYER":
                    player = 1
                elif person_type == "BYSTANDER":
                    skip = 1
                    
                if reset == 1:
                    state = State.IDLE
                    frames_w_thumbs_up = 0
                    frames_w_target_centered = 0
                    frames_w_target = 0
                    frames_w_no_target = 0
                    person_center = 0
                    confirm_timer = 0
                    closest_person_x = 0
                    person_type = ""
                
        
        # send output
        link.uart_send_status(player, skip, move, speed)


        # print screen
        # cv2.putText(frame, f"state: {state}   status:{person_type}    reset:{reset}    dir:{direction}    move:{move} speed:{speed}", (10, 25),
        #             cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        # cv2.imshow("center your face", frame)
        
        # key = cv2.waitKey(1) & 0xFF
        # if key == ord("q"):
        #     break
            

cam.stop()
# cv2.destroyAllWindows()
