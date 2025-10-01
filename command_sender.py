import paramiko
import pygame
import time
import io


HOST = 'hermit-pi5.wifi.local.cmu.edu'  # Or the Pi’s IP
USERNAME = 'hermit'
PASSWORD = 'HERMIT'

def main():


    # Initialize Pygame
    pygame.init()
    joysticks = []
    for i in range(pygame.joystick.get_count()):
        joysticks.append(pygame.joystick.Joystick(i))
        joysticks[i].init()
    

    # Activate ssh 
    ssh = paramiko.SSHClient()
    ssh.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    ssh.connect(HOST, username=USERNAME, password=PASSWORD)

    channel = ssh.get_transport().open_session()
    channel.get_pty()  # Request a pseudo-terminal (important for signal handling)
    channel.invoke_shell()  # Switch to shell mode



    # Start the receiver 
    time.sleep(0.3)
    channel.send('source capstone_soft/hermit_soft/install/setup.bash\n')
    time.sleep(0.3)
    channel.send('ros2 run hermit cmd_receiver.py\n')
    time.sleep(0.3)

    # send commands
    try: 
        while True: 
            pygame.event.pump()
            joystick = joysticks[0]
            axes = [joystick.get_axis(j) for j in range(joystick.get_numaxes())]
            buttons = [joystick.get_button(j) for j in range(joystick.get_numbuttons())]
            hats = [joystick.get_hat(j) for j in range(joystick.get_numhats())]

            # Read output from the command
            # print(len(axes), len(buttons), len(hats))

            # AXES MSGS
            axes_msg = ""
            axes_msg += f"{-axes[0]},"
            axes_msg += f"{-axes[1]},"
            axes_msg += f"{axes[4]},"
            axes_msg += f"{-axes[2]},"
            axes_msg += f"{-axes[3]},"
            axes_msg += f"{axes[5]},"
            axes_msg += f"{buttons[13]-buttons[14]},"
            axes_msg += f"{buttons[11]-buttons[12]},"

            buttons_msg = ""
            buttons_msg += f"{buttons[0]},"
            buttons_msg += f"{buttons[1]},"
            buttons_msg += f"{buttons[2]},"
            buttons_msg += f"{buttons[3]},"
            buttons_msg += f"{buttons[9]},"
            buttons_msg += f"{buttons[10]},"
            buttons_msg += "0,0,0,0,0"

            msg = f"{axes_msg}{buttons_msg}\n"
            # print(msg)
            channel.send(msg)
            while channel.recv_ready():
                output = channel.recv(1024).decode()
                print(output)

            time.sleep(1/100)

    except KeyboardInterrupt:
        pass
    finally:
        # Send Ctrl+C
        channel.send('0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0\n')
        channel.send('\x03')  # ASCII for Ctrl+C
        channel.close()
        ssh.close()
        pygame.quit()
        print("Connection closed and Pygame quit.")

if __name__ == "__main__":
    main()