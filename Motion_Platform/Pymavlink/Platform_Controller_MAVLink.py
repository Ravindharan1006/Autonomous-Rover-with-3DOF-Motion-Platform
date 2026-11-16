import time
import threading
import msvcrt
from pymavlink import mavutil

# ============================================================

# MAVLINK SETTINGS

# ============================================================

PORT = "COM11"
BAUD = 115200

ARDUINO_SYSID = 42
ARDUINO_COMPID = 191

# ============================================================

# COMMAND IDs

# ============================================================

PLATFORM_COMMAND = 31010
HOME_COMMAND     = 31011
STATUS_COMMAND   = 31012
ESTOP_COMMAND    = 31013

# ============================================================

# AUTO SEQUENCE

# ============================================================

AUTO_SEQUENCE = [
    (0.0,  0.0, 49.0),   # Neutral
    (3.0,  0.0, 48.0),   # Pitch
    (0.0,  3.0, 47.0),   # Roll
    (-3.0, 0.0, 48.0),   # Reverse pitch
    (0.0, -3.0, 49.0),   # Reverse roll
]

# ============================================================

# GLOBAL STATE

# ============================================================

program_running = True

state_lock = threading.Lock()

platform_state = "IDLE"

# ============================================================

# AUTO STATE

# ============================================================

auto_active = False
auto_paused = False

# Zero-based index

auto_step = 0

# True when current AUTO step has already been sent

auto_step_sent = False

# ============================================================

# EVENTS

# ============================================================

motion_complete_event = threading.Event()
home_complete_event = threading.Event()
estop_event = threading.Event()

# ============================================================

# CONNECT TO PIXHAWK

# ============================================================

print()
print("Connecting to Pixhawk...")
print()

master = mavutil.mavlink_connection(
PORT,
baud=BAUD
)

print("Waiting for Pixhawk heartbeat...")

master.wait_heartbeat()

print()
print("Heartbeat received!")
print()
print("Pixhawk SYSID    :", master.target_system)
print("Pixhawk COMPID   :", master.target_component)
print()

# ============================================================

# SEND COMMAND

# ============================================================

def send_command(command_id, p1=0, p2=0, p3=0):


    master.mav.command_long_send(
        ARDUINO_SYSID,
        ARDUINO_COMPID,
        command_id,
        0,
        p1,
        p2,
        p3,
        0,
        0,
        0,
        0
    )


# ============================================================

# MAVLINK RECEIVER

# ============================================================

def mavlink_receiver():


    global platform_state

    while program_running:

        msg = master.recv_msg()

        if msg is None:
            time.sleep(0.01)
            continue

        # ----------------------------------------------------
        # Only accept Arduino messages
        # ----------------------------------------------------

        if msg.get_srcSystem() != ARDUINO_SYSID:
            continue

        if msg.get_srcComponent() != ARDUINO_COMPID:
            continue

        # ----------------------------------------------------
        # Only process STATUSTEXT
        # ----------------------------------------------------

        if msg.get_type() != "STATUSTEXT":
            continue

        text = msg.text

        if isinstance(text, bytes):
            text = text.decode(
                "utf-8",
                errors="ignore"
            )

        text = text.rstrip("\x00")

        print()
        print(f"[ARDUINO] {text}")

        # ====================================================
        # MOTION STARTED
        # ====================================================

        if "MOTION STARTED" in text:

            with state_lock:
                platform_state = "MOVING"

        # ====================================================
        # TARGET REACHED
        # ====================================================

        elif "TARGET REACHED" in text:

            with state_lock:
                platform_state = "IDLE"

            motion_complete_event.set()

        # ====================================================
        # HOME STARTED
        # ====================================================

        elif "HOME STARTED" in text:

            with state_lock:
                platform_state = "HOMING"

        # ====================================================
        # HOME REACHED
        # ====================================================

        elif "HOME REACHED" in text:

            with state_lock:
                platform_state = "IDLE"

            home_complete_event.set()

        # ====================================================
        # EMERGENCY STOP
        # ====================================================

        elif "EMERGENCY STOP" in text:

            with state_lock:
                platform_state = "ESTOPPED"

            estop_event.set()

        # ====================================================
        # MOVE REJECTED
        # ====================================================

        elif "MOVE REJECTED" in text:

            with state_lock:
                platform_state = "ESTOPPED"

            estop_event.set()


# ============================================================

# START RECEIVER THREAD

# ============================================================

receiver_thread = threading.Thread(
target=mavlink_receiver,
daemon=True
)

receiver_thread.start()

# ============================================================

# SEND PLATFORM POSE

# ============================================================

def send_platform_pose(pitch, roll, height):


    global platform_state

    motion_complete_event.clear()
    estop_event.clear()

    with state_lock:
        platform_state = "MOVING"

    print()
    print("========================================")
    print("        SENDING PLATFORM COMMAND")
    print("========================================")
    print(f"Pitch  : {pitch}")
    print(f"Roll   : {roll}")
    print(f"Height : {height}")
    print("========================================")

    send_command(
    PLATFORM_COMMAND,
    pitch,
    roll,
    height
    )
    

# ============================================================

# REQUEST STATUS

# ============================================================

def request_status():


    print()
    print("========================================")
    print("        REQUESTING PLATFORM STATUS")
    print("========================================")

    send_command(STATUS_COMMAND)


# ============================================================

# REQUEST HOME

# ============================================================

def request_home():

    home_complete_event.clear()

    print()
    print("========================================")
    print("          SENDING HOME COMMAND")
    print("========================================")

    send_command(HOME_COMMAND)

# ============================================================

# REQUEST ESTOP

# ============================================================

def request_estop():

    print()
    print("========================================")
    print("       SENDING EMERGENCY STOP")
    print("========================================")

    send_command(ESTOP_COMMAND)
    
# ============================================================

# START ONE AUTO STEP

# ============================================================

def start_auto_step():

    global auto_step_sent

    if auto_step >= len(AUTO_SEQUENCE):
        return

    pitch, roll, height = AUTO_SEQUENCE[auto_step]

    print()
    print("========================================")
    print(
        f"          AUTO STEP "
        f"{auto_step + 1} / "
        f"{len(AUTO_SEQUENCE)}"
    )
    print("========================================")

    print(f"Pitch  : {pitch}")
    print(f"Roll   : {roll}")
    print(f"Height : {height}")

    print()
    print("Sending PLATFORM COMMAND...")

    # --------------------------------------------------------
    # IMPORTANT:
    #
    # This is the ONLY place where an AUTO step is sent.
    # There is no second AUTO worker.
    # --------------------------------------------------------

    send_platform_pose(
        pitch,
        roll,
        height
    )

    auto_step_sent = True
    
    # ============================================================

    # PRINT AUTO MENU

    # ============================================================

def print_auto_running_menu():

    with state_lock:
        current_state = platform_state

    print()
    print("========================================")
    print("          AUTO SEQUENCE RUNNING")
    print("========================================")

    if auto_step < len(AUTO_SEQUENCE):

        pitch, roll, height = AUTO_SEQUENCE[auto_step]

        print(
            f"Step   : {auto_step + 1} / "
            f"{len(AUTO_SEQUENCE)}"
        )

        print(f"Pitch  : {pitch}")
        print(f"Roll   : {roll}")
        print(f"Height : {height}")

    print(f"State  : {current_state}")

    print()
    print("1. STATUS")
    print("2. EMERGENCY STOP")
    print("3. HOME")
    print("4. WAIT")
    print("5. PAUSE AUTO")
    print("Q. QUIT")

    print("========================================")
    print("Select option: ", end="", flush=True)
    
    # ============================================================

    # PRINT PAUSED MENU

    # ============================================================

def print_auto_paused_menu():

    print()
    print("========================================")
    print("          AUTO SEQUENCE PAUSED")
    print("========================================")

    if auto_step < len(AUTO_SEQUENCE):

        print(
            f"Interrupted step : "
            f"{auto_step + 1}"
        )

    print()
    print("1. STATUS")
    print("2. HOME")
    print("3. CONTINUE AUTO")
    print("Q. QUIT")

    print("========================================")
    print("Select option: ", end="", flush=True)
        
    # ============================================================

    # RUN AUTO

    #

    # SINGLE AUTO STATE MACHINE

    # ============================================================

def run_auto():

    global auto_active
    global auto_paused
    global auto_step
    global auto_step_sent
    global program_running

    # --------------------------------------------------------
    # INITIALIZE AUTO
    # --------------------------------------------------------

    auto_active = True
    auto_paused = False
    auto_step = 0
    auto_step_sent = False

    motion_complete_event.clear()
    home_complete_event.clear()
    estop_event.clear()

    print()
    print("========================================")
    print("          STARTING AUTO SEQUENCE")
    print("========================================")

    # --------------------------------------------------------
    # Send FIRST step exactly once
    # --------------------------------------------------------

    start_auto_step()

    menu_printed = False

    # ========================================================
    #                    AUTO LOOP
    # ========================================================

    while (
        auto_active
        and program_running
    ):

        # ====================================================
        # AUTO COMPLETE
        # ====================================================

        # if auto_step >= len(AUTO_SEQUENCE):

        #     auto_active = False

        #     print()
        #     print()
        #     print("========================================")
        #     print("       AUTO SEQUENCE COMPLETE")
        #     print("========================================")

        #     print()
        #     print("Returning to PLATFORM CONTROL...")

        #     return
        
        if auto_step >= len(AUTO_SEQUENCE):

            print()
            print("========================================")
            print("       SHIP MOTION CYCLE REPEATING")
            print("========================================")

            auto_step = 0
            auto_step_sent = False

        # ====================================================
        # PAUSED
        # ====================================================

        if auto_paused:

            if not menu_printed:

                print_auto_paused_menu()

                menu_printed = True

            # -----------------------------------------------
            # Check keyboard without blocking
            # -----------------------------------------------

            if not msvcrt.kbhit():

                time.sleep(0.05)
                continue

            choice = msvcrt.getwch().upper()

            print(choice)

            # -----------------------------------------------
            # STATUS
            # -----------------------------------------------

            if choice == "1":

                request_status()
                menu_printed = False

            # -----------------------------------------------
            # HOME
            # -----------------------------------------------

            elif choice == "2":

                request_home()

                print()
                print(
                    "HOME command sent."
                )

                print(
                    "Waiting for HOME REACHED..."
                )

                # -------------------------------------------
                # Wait for HOME
                #
                # This is intentionally blocking because
                # HOME is an explicit user-selected action.
                # -------------------------------------------

                while program_running:

                    if home_complete_event.wait(0.05):

                        home_complete_event.clear()

                        print()
                        print("========================================")
                        print("             HOME COMPLETE")
                        print("========================================")

                        # -----------------------------------
                        # IMPORTANT:
                        #
                        # auto_step is NOT changed.
                        # Therefore CONTINUE AUTO will
                        # repeat the interrupted step.
                        # -----------------------------------

                        break

                    # If ESTOP occurs while homing
                    if estop_event.is_set():

                        estop_event.clear()

                        print()
                        print(
                            "HOME interrupted by ESTOP."
                        )

                        break

                menu_printed = False

            # -----------------------------------------------
            # CONTINUE AUTO
            # -----------------------------------------------

            elif choice == "3":

                with state_lock:
                    current_state = platform_state

                if current_state == "ESTOPPED":

                    print()
                    print(
                        "Cannot continue while platform "
                        "is ESTOPPED."
                    )

                    print(
                        "HOME the platform first."
                    )

                    menu_printed = False
                    continue

                print()
                print("========================================")
                print(
                    f"RESTARTING AUTO STEP "
                    f"{auto_step + 1}"
                )
                print("========================================")

                # -------------------------------------------
                # DO NOT increment auto_step
                # -------------------------------------------

                auto_paused = False
                auto_step_sent = False
                menu_printed = False

                # -------------------------------------------
                # Send the interrupted step again
                # -------------------------------------------

                start_auto_step()
                
            elif choice == "5":
                auto_paused = True
                menu_printed = False
                print("\nAUTO PAUSED.")
                print("The current motor movement will finish.")
                print("Use CONTINUE AUTO to resume.")

            # -----------------------------------------------
            # QUIT
            # -----------------------------------------------

            elif choice == "Q":

                auto_active = False
                program_running = False

                print()
                print("Exiting AUTO...")

                return

            else:

                print()
                print("Invalid option.")

                menu_printed = False

            continue

        # ====================================================
        # RUNNING
        # ====================================================

        # ----------------------------------------------------
        # Make sure current step was sent
        # ----------------------------------------------------

        if not auto_step_sent:

            start_auto_step()
            menu_printed = False

        # ----------------------------------------------------
        # Check ESTOP
        # ----------------------------------------------------

        if estop_event.is_set():

            estop_event.clear()

            auto_paused = True
            menu_printed = False

            print()
            print("========================================")
            print("       AUTO SEQUENCE PAUSED")
            print("========================================")

            print(
                f"Interrupted step : "
                f"{auto_step + 1}"
            )

            continue

        # ----------------------------------------------------
        # TARGET REACHED
        #
        # This is the ONLY event that advances AUTO.
        # ----------------------------------------------------

        if motion_complete_event.is_set():

            motion_complete_event.clear()

            print()
            print("========================================")
            print(
                f"AUTO STEP "
                f"{auto_step + 1} COMPLETED"
            )
            print("========================================")

            # -----------------------------------------------
            # Advance to next step
            # -----------------------------------------------

            auto_step += 1

            auto_step_sent = False
            menu_printed = False

            # -----------------------------------------------
            # If this was the final step, loop will return
            # to AUTO COMPLETE.
            # -----------------------------------------------

            if auto_step < len(AUTO_SEQUENCE):

                # -------------------------------------------
                # Automatically start next step
                # -------------------------------------------

                start_auto_step()

            continue

        # ====================================================
        # RUNNING MENU
        # ====================================================

        if not menu_printed:

            print_auto_running_menu()

            menu_printed = True

        # ----------------------------------------------------
        # Check keyboard WITHOUT blocking
        # ----------------------------------------------------

        if not msvcrt.kbhit():

            time.sleep(0.05)

            continue

        choice = msvcrt.getwch().upper()

        print(choice)

        menu_printed = False

        # ====================================================
        # STATUS
        # ====================================================

        if choice == "1":

            request_status()

        # ====================================================
        # EMERGENCY STOP
        # ====================================================

        elif choice == "2":

            request_estop()

            print()
            print(
                "Waiting for EMERGENCY STOP..."
            )

            # -----------------------------------------------
            # Wait only for ESTOP confirmation.
            # -----------------------------------------------

            while program_running:

                if estop_event.wait(0.05):

                    estop_event.clear()

                    break

            auto_paused = True

            print()
            print("========================================")
            print("       AUTO SEQUENCE PAUSED")
            print("========================================")

            print(
                f"Interrupted step : "
                f"{auto_step + 1}"
            )

        # ====================================================
        # HOME
        # ====================================================

        elif choice == "3":

            # -----------------------------------------------
            # HOME means AUTO is paused.
            # -----------------------------------------------

            auto_paused = True

            request_home()

            print()
            print(
                "HOME command sent."
            )

            print(
                "AUTO is now paused."
            )

            print(
                "Use the paused menu after "
                "HOME REACHED."
            )

        # ====================================================
        # WAIT
        # ====================================================

        elif choice == "4":

            print()
            print("========================================")
            print("       WAITING FOR TARGET REACHED")
            print("========================================")

            # -----------------------------------------------
            # WAIT is a user-selected monitoring mode.
            #
            # The automatic sequence still only advances
            # when TARGET REACHED is received.
            # -----------------------------------------------

            while program_running:

                if motion_complete_event.wait(0.05):

                    motion_complete_event.clear()

                    print()
                    print("========================================")
                    print(
                        f"AUTO STEP "
                        f"{auto_step + 1} COMPLETED"
                    )
                    print("========================================")

                    auto_step += 1
                    auto_step_sent = False

                    # ---------------------------------------
                    # ESTOP has priority
                    # ---------------------------------------

                    if estop_event.is_set():

                        estop_event.clear()

                        auto_paused = True

                        break

                    # ---------------------------------------
                    # Start next step automatically
                    # ---------------------------------------

                    if auto_step < len(AUTO_SEQUENCE):

                        start_auto_step()

                    break

                # -------------------------------------------
                # ESTOP during WAIT
                # -------------------------------------------

                if estop_event.is_set():

                    estop_event.clear()

                    auto_paused = True

                    print()
                    print(
                        "AUTO SEQUENCE PAUSED."
                    )

                    print(
                        f"Interrupted step : "
                        f"{auto_step + 1}"
                    )

                    break

                time.sleep(0.05)

        # ====================================================
        # QUIT
        # ====================================================

        elif choice == "Q":

            auto_active = False
            program_running = False

            print()
            print("Exiting AUTO...")

            return

        else:

            print()
            print("Invalid option.")

    print()
    print("AUTO stopped.")
        
    # ============================================================

    # MANUAL POSE

    # ============================================================

def run_manual():

    print()
    print("========================================")
    print("             MANUAL POSE")
    print("========================================")

    try:

        pitch = float(
            input("Pitch  : ")
        )

        roll = float(
            input("Roll   : ")
        )

        height = float(
            input("Height : ")
        )

    except ValueError:

        print()
        print("Invalid numeric input.")

        return

    send_platform_pose(
        pitch,
        roll,
        height
    )

    while program_running:

        with state_lock:
            current_state = platform_state

        # ----------------------------------------------------
        # Motion complete
        # ----------------------------------------------------

        if motion_complete_event.is_set():

            motion_complete_event.clear()

            print()
            print("========================================")
            print("       MANUAL MOTION COMPLETE")
            print("========================================")

            return

        # ----------------------------------------------------
        # ESTOP
        # ----------------------------------------------------

        if estop_event.is_set():

            estop_event.clear()

            print()
            print("========================================")
            print("       MANUAL MOTION ESTOPPED")
            print("========================================")

            return

        print()
        print("========================================")
        print("       MANUAL MOTION RUNNING")
        print("========================================")

        print(f"State : {current_state}")

        print()
        print("1. STATUS")
        print("2. EMERGENCY STOP")
        print("3. HOME")
        print("4. WAIT")
        print("Q. QUIT")

        print("========================================")

        choice = input(
            "Select option: "
        ).strip().upper()

        # ----------------------------------------------------
        # STATUS
        # ----------------------------------------------------

        if choice == "1":

            request_status()

        # ----------------------------------------------------
        # ESTOP
        # ----------------------------------------------------

        elif choice == "2":

            request_estop()

            print()
            print(
                "Waiting for EMERGENCY STOP..."
            )

            while program_running:

                if estop_event.wait(0.05):

                    estop_event.clear()

                    break

            print(
                "Manual motion stopped."
            )

            return

        # ----------------------------------------------------
        # HOME
        # ----------------------------------------------------

        elif choice == "3":

            home_complete_event.clear()

            request_home()

            print()
            print(
                "HOME command sent."
            )

            print(
                "Waiting for HOME REACHED..."
            )

            while program_running:

                if home_complete_event.wait(0.05):

                    home_complete_event.clear()

                    print()
                    print(
                        "HOME completed."
                    )

                    return

        # ----------------------------------------------------
        # WAIT
        # ----------------------------------------------------

        elif choice == "4":

            print()
            print(
                "Waiting for TARGET REACHED..."
            )

            while program_running:

                if motion_complete_event.wait(0.05):

                    motion_complete_event.clear()

                    print()
                    print(
                        "Manual motion completed."
                    )

                    return

                if estop_event.is_set():

                    estop_event.clear()

                    print()
                    print(
                        "Manual motion ESTOPPED."
                    )

                    return

                time.sleep(0.05)

        # ----------------------------------------------------
        # QUIT
        # ----------------------------------------------------

        elif choice == "Q":

            return

        else:

            print()
            print("Invalid option.")


    # ============================================================

    # MAIN MENU

    # ============================================================

def main_menu():

    global program_running

    while program_running:

        print()
        print()
        print("========================================")
        print("          PLATFORM CONTROL")
        print("========================================")
        print()
        print("1. AUTO SEQUENCE")
        print("2. MANUAL POSE")
        print("3. HOME")
        print("4. STATUS")
        print("5. EMERGENCY STOP")
        print("Q. QUIT")
        print()

        choice = input(
            "Select option: "
        ).strip().upper()

        # ====================================================
        # AUTO
        # ====================================================

        if choice == "1":

            run_auto()

        # ====================================================
        # MANUAL
        # ====================================================

        elif choice == "2":

            run_manual()

        # ====================================================
        # HOME
        # ====================================================

        elif choice == "3":

            home_complete_event.clear()

            request_home()

            print()
            print(
                "HOME command sent."
            )

        # ====================================================
        # STATUS
        # ====================================================

        elif choice == "4":

            request_status()

        # ====================================================
        # ESTOP
        # ====================================================

        elif choice == "5":

            request_estop()

        # ====================================================
        # QUIT
        # ====================================================

        elif choice == "Q":

            program_running = False

            print()
            print("Exiting...")

        else:

            print()
            print("Invalid option.")


# ============================================================

# PROGRAM START

# ============================================================

try:

    main_menu()

except KeyboardInterrupt:

    print()
    print("Keyboard interrupt.")

finally:

    program_running = False
    auto_active = False

    print()
    print("Program stopped.")
