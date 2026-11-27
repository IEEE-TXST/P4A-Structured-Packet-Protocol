/* ==========================================================================
 *  P4A DEMO 1: A PACKET PROTOCOL AND ITS STATE MACHINE, A STEP-BY-STEP LADDER
 * ==========================================================================
 *
 *  Goal: teach the board to receive a structured MESSAGE (a "packet") over
 *  the serial line, check that it arrived intact, and tell you what it
 *  contained.
 *
 *  Why not just send plain text? Because plain text has no clear start, no
 *  clear end, and no way to notice if a character got corrupted on the
 *  wire. Real devices (GPS modules, modems, sensors) talk in packets with
 *  a fixed format. This demo builds the receiving side of one.
 *
 *  THE PACKET FORMAT
 *
 *      START   CMD    LEN    PAYLOAD (LEN bytes)    CRC8
 *      0x7E    1 byte 1 byte 0 to 32 bytes          1 byte
 *
 *    START   a fixed marker, 0x7E, so the receiver knows a packet begins
 *    CMD     which command this is
 *    LEN     how many payload bytes follow
 *    PAYLOAD the command's data
 *    CRC8    a checksum of CMD, LEN and PAYLOAD (not START), so the
 *            receiver can tell if any byte was damaged
 *
 *  This file starts almost empty on purpose. The code for each step is
 *  already here, but turned OFF (commented out). You switch it on one step
 *  at a time, run it on the board, and see what changed.
 *
 *  BEFORE YOU START: SET UP YOUR PROJECT (2 quick steps)
 *
 *    1. Create a new project with the SDK wizard. The P0 manual, Section 9,
 *       Step 1, shows exactly how.
 *    2. Paste this whole file over the contents of your project's main
 *       source file.
 *
 *    Keep the pin_mux.c the wizard made. This demo only uses the serial
 *    pins, which it already sets up.
 *
 *  HOW TO USE THIS FILE
 *
 *    1. Read the STEP box. It explains the idea in plain words.
 *    2. Select ALL the grey "//" code lines under it (the whole block).
 *    3. Press  Cmd + /  (Mac)  or  Ctrl + /  (Windows)  to turn them ON.
 *    4. Build, flash, and watch the terminal.
 *    5. Do the "TRY IT" exercise, then move on to the next STEP.
 *
 *  Do the steps IN ORDER. Each step is one self-contained block, so after
 *  you turn on a step the program always builds and runs with no errors.
 *  Each box has a "NEEDS" line telling you which earlier steps must be on.
 *
 *  THE ONE RULE
 *
 *    Text inside  / * ... * /  boxes is explanation. Leave it alone.
 *    Lines starting with  //  are code that is switched off. Those are the
 *    only lines you ever turn on.
 *
 *  HOW THIS FILE IS LAID OUT
 *
 *    PART A (STEPS 1 to 4, above main): builds the receiving machinery.
 *    Nothing runs yet. Each step just needs to build with no errors.
 *
 *    PART B (STEPS 5 to 6, inside main): starts it and feeds it bytes. At
 *    the bottom of this file there is a tiny Python script that sends test
 *    packets from your computer.
 * ========================================================================== */


/* --------------------------------------------------------------------------
 *  INCLUDES (already on, nothing to do)
 *
 *  This demo uses the normal PRINTF and GETCHAR on the debug serial line,
 *  because a human (you) is watching the text. The next demo gives that up.
 * -------------------------------------------------------------------------- */

#include "board.h"
#include "pin_mux.h"
#include "clock_config.h"
#include "fsl_debug_console.h"





/* ==========================================================================
 *  PART A, STEP 1: THE PARTS OF A PACKET AND THE PARSER'S MEMORY
 *
 *  CONCEPT
 *    PKT_START     the marker byte, 0x7E
 *    MAX_PAYLOAD   the biggest payload we will accept, 32 bytes
 *
 *    A STATE MACHINE is a way to do a job in stages, remembering which
 *    stage you are in. Bytes arrive one at a time. After each byte, the
 *    parser must know "where am I in the packet?". That memory is the
 *    state.
 *
 *    proto_state_t, the big picture:
 *      Idle         waiting for a START byte
 *      Receiving    collecting the packet's fields
 *      Validating   the whole packet is in, check the CRC
 *      Dispatching  act on it (here, just print it)
 *
 *    proto_field_t, which field are we collecting right now (only used
 *    while Receiving): the command, the length, the payload, or the CRC.
 *
 *    The variables s_state, s_field, s_cmd, ... hold everything the parser
 *    has collected so far. They live outside any function so they KEEP
 *    their values between calls. The parser is called once per byte and
 *    must remember where it left off. Local variables are forgotten each
 *    time a function ends.
 *
 *  NEEDS: nothing. Safe to flash right away.
 *
 *  TRY IT
 *    Turn the whole block on and build. Draw the four states on paper
 *    as circles. Which one does the machine start in?
 *
 *  NEXT: go to STEP 2.
 * ========================================================================== */

//#define PKT_START 0x7EU
//#define MAX_PAYLOAD 32U
//
//typedef enum
//{
//    kProto_Idle,
//    kProto_Receiving,
//    kProto_Validating,
//    kProto_Dispatching
//} proto_state_t;
//
//typedef enum
//{
//    kField_Cmd,
//    kField_Len,
//    kField_Payload,
//    kField_Crc
//} proto_field_t;
//
//proto_state_t s_state = kProto_Idle;
//proto_field_t s_field;
//uint8_t s_cmd;
//uint8_t s_len;
//uint8_t s_payload[MAX_PAYLOAD];
//uint8_t s_payloadCount;
//uint8_t s_crcReceived;





/* ==========================================================================
 *  PART A, STEP 2: THE CHECKSUM (CRC-8)
 *
 *  CONCEPT
 *    How can the receiver tell if a byte was damaged by electrical noise?
 *    The sender computes a small number from all the other bytes and
 *    sends it along: a CHECKSUM. The receiver computes the same number
 *    itself and compares. If they differ, something changed in transit.
 *
 *    A simple "add all the bytes" checksum misses many errors, for example
 *    two bytes swapped. CRC-8 is much better. How it works, loosely:
 *
 *      for each byte:
 *        mix the byte into the running value with XOR
 *        then do 8 rounds of: shift left one bit, and if a 1 fell off the
 *        left end, XOR in a fixed magic number (0x07)
 *
 *    You do not need to understand the maths to use it. What matters is
 *    that both sides run the EXACT same algorithm, or every packet would
 *    look corrupted.
 *
 *    This one is called CRC-8/SMBUS. A famous test: the CRC of the text
 *    "123456789" must come out as 0xF4. This code was checked against that.
 *
 *  NEEDS: STEP 1 already on. Safe to flash right away.
 *
 *  TRY IT
 *    Turn the block on and build. You cannot see the result yet. Later in
 *    this file, a Python script will compute the same CRC independently so
 *    you can see them agree.
 *
 *  NEXT: go to STEP 3.
 * ========================================================================== */

//uint8_t Crc8(const uint8_t *data, uint32_t len)
//{
//    uint8_t crc = 0x00U;
//    uint32_t i, b;
//
//    for (i = 0U; i < len; i++)
//    {
//        crc ^= data[i];
//
//        for (b = 0U; b < 8U; b++)
//        {
//            crc = (crc & 0x80U) ? (uint8_t)((crc << 1) ^ 0x07U) : (uint8_t)(crc << 1);
//        }
//    }
//
//    return crc;
//}





/* ==========================================================================
 *  PART A, STEP 3: REPORT WHAT ARRIVED
 *
 *  CONCEPT
 *    PrintParsedPacket runs when a full packet has arrived. It:
 *
 *      1. rebuilds the exact bytes the sender's CRC covered: CMD, LEN, and
 *         the payload
 *      2. computes the CRC itself
 *      3. prints the command, the length, every payload byte in hex, both
 *         CRCs (the one RECEIVED and the one COMPUTED), and OK or MISMATCH
 *
 *    Recomputing the CRC yourself instead of trusting the sender is the
 *    whole point of a CRC. A mismatch means the packet got damaged on the
 *    way, or the sender has a bug.
 *
 *    "%02X" prints a number in hexadecimal, at least 2 digits wide.
 *
 *  NEEDS: STEPS 1 and 2 already on. Safe to flash right away.
 *
 *  TRY IT
 *    Turn the block on and build.
 *
 *  NEXT: go to STEP 4.
 * ========================================================================== */

//void PrintParsedPacket(void)
//{
//    uint8_t computedCrc[MAX_PAYLOAD + 2U];
//    uint8_t crcCheck;
//    uint32_t i;
//
//    computedCrc[0] = s_cmd;
//    computedCrc[1] = s_len;
//
//    for (i = 0U; i < s_len; i++)
//    {
//        computedCrc[2U + i] = s_payload[i];
//    }
//
//    crcCheck = Crc8(computedCrc, 2U + s_len);
//
//    PRINTF("parsed packet: cmd=0x%02X len=%u payload=[", s_cmd, s_len);
//
//    for (i = 0U; i < s_len; i++)
//    {
//        PRINTF("%02X ", s_payload[i]);
//    }
//
//    PRINTF("] crc_received=0x%02X crc_computed=0x%02X -> %s\r\n", s_crcReceived, crcCheck,
//           (s_crcReceived == crcCheck) ? "OK" : "MISMATCH");
//}





/* ==========================================================================
 *  PART A, STEP 4: THE STATE MACHINE ITSELF
 *
 *  CONCEPT
 *    ProtoFeedByte is called ONCE FOR EVERY BYTE that arrives. Each call
 *    moves the machine along a little.
 *
 *    IDLE
 *      Looking for 0x7E. Any other byte is noise between packets and is
 *      ignored. When 0x7E arrives: go to RECEIVING and expect the command
 *      next. Ignoring junk until a START shows up is what makes the
 *      parser recover by itself after garbage.
 *
 *    RECEIVING, which depends on s_field:
 *      Cmd      save the byte as the command, expect Len next
 *      Len      save as the length. But CLAMP it: if the byte says 200 but
 *               our payload array holds only 32, cap it at 32. Without the
 *               clamp, a corrupted length would make us write past the end
 *               of the array and overwrite other memory. If the length is
 *               0 there is no payload, so skip straight to the CRC.
 *      Payload  store the byte, count it. When all LEN bytes are in, expect
 *               the CRC next.
 *      Crc      save the byte. The packet is complete: go to VALIDATING.
 *
 *    VALIDATING
 *      Move to DISPATCHING, print the packet (STEP 3), and go back to
 *      IDLE, ready for the next one. In the next demo, "dispatching" will
 *      actually carry out the command and send a reply.
 *
 *  NEEDS: STEPS 1 to 3 already on. Safe to flash right away.
 *
 *  TRY IT
 *    Turn the block on and build. Trace this packet through the machine by
 *    hand, byte by byte, and write down the state and field after each:
 *
 *        7E 04 00 54
 *
 *    (START, command 4, length 0, CRC 0x54.) How many bytes does it take to
 *    get back to Idle?
 *
 *  NEXT: go to STEP 5 inside main().
 * ========================================================================== */

//void ProtoFeedByte(uint8_t b)
//{
//    if (s_state == kProto_Idle)
//    {
//        if (b == PKT_START)
//        {
//            s_state = kProto_Receiving;
//            s_field = kField_Cmd;
//        }
//
//        return;
//    }
//
//    if (s_state == kProto_Receiving)
//    {
//        switch (s_field)
//        {
//            case kField_Cmd:
//                s_cmd = b;
//                s_field = kField_Len;
//                break;
//
//            case kField_Len:
//                s_len = (b > MAX_PAYLOAD) ? MAX_PAYLOAD : b;
//                s_payloadCount = 0U;
//                s_field = (s_len > 0U) ? kField_Payload : kField_Crc;
//                break;
//
//            case kField_Payload:
//                s_payload[s_payloadCount++] = b;
//
//                if (s_payloadCount >= s_len)
//                {
//                    s_field = kField_Crc;
//                }
//                break;
//
//            case kField_Crc:
//                s_crcReceived = b;
//                s_state = kProto_Validating;
//                break;
//        }
//    }
//
//    if (s_state == kProto_Validating)
//    {
//        s_state = kProto_Dispatching;
//
//        PrintParsedPacket();
//
//        s_state = kProto_Idle;
//    }
//}





int main(void)
{

    /* ======================================================================
     *  PART B, STEP 5: WAKE UP THE BOARD
     *
     *  CONCEPT
     *    Three setup calls run once, in this order, before anything else:
     *
     *      BOARD_InitPins()          decide what each pin does
     *      BOARD_BootClockRUN()      start the clock (the chip's heartbeat)
     *      BOARD_InitDebugConsole()  open the serial line to your computer
     *
     *    Then a short banner.
     *
     *  NEEDS: nothing from Part A. Safe to flash right away.
     *
     *  TRY IT
     *    Turn the block on, flash, open the terminal. You should see the
     *    banner. Change it to your own words.
     *
     *  NEXT: go to STEP 6.
     * ==================================================================== */

    //BOARD_InitPins();
    //BOARD_BootClockRUN();
    //BOARD_InitDebugConsole();
    //
    //PRINTF("\r\n=== P4-A Session 1: protocol state machine ===\r\n");
    //PRINTF("Send raw packets (START 0x7E, CMD, LEN, PAYLOAD, CRC8) from a Python\r\n");
    //PRINTF("script and watch them get parsed here.\r\n\r\n");





    /* ======================================================================
     *  PART B, STEP 6: FEED THE MACHINE
     *
     *  CONCEPT
     *    An endless loop with two lines. GETCHAR() waits until one byte
     *    arrives on the serial line and hands it to us. ProtoFeedByte does
     *    all the real work with it. Simple, and it is enough for a first
     *    test. (The next demo replaces GETCHAR with an interrupt-fed
     *    buffer, so the program never has to stand still waiting.)
     *
     *  NEEDS: STEPS 1 to 5 all on. Safe to flash right away.
     *
     *  TRY IT
     *    Turn this on and flash. Nothing prints yet because nothing has
     *    sent a packet. Use the Python script at the bottom of this file to
     *    send one, then watch the terminal.
     *
     *    NOTE: you cannot type 0x7E into a normal terminal, because it is
     *    not a normal keyboard character. That is why a script is needed.
     *
     *  NEXT: go to the Python section below.
     * ==================================================================== */

    //for (;;)
    //{
    //    uint8_t b = (uint8_t)GETCHAR();
    //
    //    ProtoFeedByte(b);
    //}

}





/* ==========================================================================
 *  SEND TEST PACKETS FROM PYTHON
 *
 *  Only one program can use the serial port at a time. So: close your
 *  terminal window first. Then run this on your computer (it needs the
 *  pyserial library: pip3 install pyserial). Replace the port name with
 *  your board's port; a project leader can tell you what it is.
 *
 *      import serial, time
 *
 *      ser = serial.Serial("/dev/tty.usbmodemXXXX", 115200, timeout=1)
 *
 *      # GET_VERSION command: START CMD LEN CRC
 *      ser.write(bytes([0x7E, 0x04, 0x00, 0x54]))
 *
 *      time.sleep(0.5)
 *      print(ser.read(200).decode(errors="replace"))
 *
 *  The board's reply is the text it PRINTS, so we read it back and show
 *  it. You should see something like:
 *
 *      parsed packet: cmd=0x04 len=0 payload=[] crc_received=0x54
 *      crc_computed=0x54 -> OK
 *
 *  More packets to try, ready to paste in place of the write line:
 *
 *      # SET_LED with 3 payload bytes (255, 128, 16)
 *      ser.write(bytes([0x7E, 0x03, 0x03, 0xFF, 0x80, 0x10, 0x71]))
 *
 *      # same packet as the first one, but with a WRONG checksum
 *      ser.write(bytes([0x7E, 0x04, 0x00, 0x55]))
 *
 *      # junk bytes first, then a good packet
 *      ser.write(bytes([0x11, 0x22, 0x33, 0x7E, 0x04, 0x00, 0x54]))
 *
 *
 *  EXERCISES
 *
 *  1. Send the wrong checksum. Use the second packet above. What does the
 *     board print? Is "MISMATCH" shown, and do the received and computed
 *     CRCs differ? Why did the machine still print the packet instead of
 *     throwing it away? (In the next demo, a mismatch gets a NAK reply.)
 *
 *  2. Send junk first. Use the third packet above. Does the machine still
 *     find the real packet inside the noise? Which state ignored the junk?
 *
 *  3. Send a packet in two halves. Write the first 3 bytes, wait 2
 *     seconds, then write the rest. Does the machine still parse it? This
 *     is why a state machine is used: it can make progress with however
 *     many bytes have arrived so far.
 *
 *  4. Try an impossible length. Send  7E 01 C8  (a length of 200)
 *     followed by 33 zero bytes:
 *
 *         ser.write(bytes([0x7E, 0x01, 0xC8] + [0x00] * 33))
 *
 *     The machine clamps the length to 32, so it waits for 32 payload
 *     bytes plus the CRC, which is exactly the 33 zeros. What does the
 *     board print for len=? Which line of code made that happen? What
 *     could have gone wrong without it? (And why does the CRC show
 *     MISMATCH?)
 *
 *  5. Compute a CRC yourself. In Python, paste the algorithm below and
 *     check that it gives 0xF4 for the text "123456789":
 *
 *         def crc8(data):
 *             crc = 0
 *             for byte in data:
 *                 crc ^= byte
 *                 for _ in range(8):
 *                     crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
 *             return crc
 *
 *         print(hex(crc8(b"123456789")))
 *
 *     Then use it to make your own packet and send it.
 *
 *  6. Challenge: design your OWN packet format. Pick a different START
 *     byte, or put the length before the command. Change the firmware and
 *     the Python together so they agree exactly. There is no single
 *     correct format. What matters is that both sides agree.
 *
 *  WHERE TO GO NEXT
 *    Demo 2: a full protocol. Four real commands (read the accelerometer,
 *    read the ADC, set the LED, get the version), proper ACK and NAK
 *    replies, and a Python tool that talks to the board.
 * ========================================================================== */
