// Tina Quach
// 1002225646
// CSE-3320-003

/* Copyright (c) 2025 Trevor Bakker
*
* This program is free software: you can redistribute it and/or modify
* it under the terms of the GNU General Public License as published by
* the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*
* This program is distributed in the hope that it will be useful,
* but WITHOUT ANY WARRANTY; without even the implied warranty of
* MERCHANTABILTY or FITNESS FOR A PARTICULAR PURPOSE.  See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU General Public License
* along with this program.  If not, see <http://www.gnu.org/license/>.
*/

#define _GNU_SOURCE

#include <pthread.h>
#include <semaphore.h>
#include <unistd.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <errno.h>
#include <assert.h>
#include <time.h>

/*** Constants that define parameters of the simulation ***/

#define MAX_RUNWAY_CAPACITY 2    /* Number of aircraft that can use runway simultaneously */
#define CONTROLLER_LIMIT 8       /* Number of aircraft the controller can manage before break */
#define MAX_AIRCRAFT 1000        /* Maximum number of aircraft in the simulation */
#define FUEL_MIN 20              /* Minimum fuel reserve in seconds */
#define FUEL_MAX 60              /* Maximum fuel reserve in seconds */
#define EMERGENCY_TIMEOUT 30     /* Max wait time for emergency aircraft in seconds */
#define DIRECTION_SWITCH_TIME 5  /* Time required to switch runway direction */
#define DIRECTION_LIMIT 3        /* Max consecutive aircraft in same direction */

#define COMMERCIAL 0
#define CARGO 1
#define EMERGENCY 2

#define NORTH 0
#define SOUTH 1
#define EAST  2
#define WEST  4

#define MAX_QUEUE MAX_AIRCRAFT

// mutex to prevent multiple threads from accessing shared resource at same time
static pthread_mutex_t runway_lock;

// condition variables
static pthread_cond_t empty_runway; // planes wait until runaway conditions allow entry

/* basic information about simulation.  they are printed/checked at the end 
 * and in assert statements during execution. 
 */
static int aircraft_on_runway = 0;       /* Total number of aircraft currently on runway */
static int commercial_on_runway = 0;     /* Total number of commercial aircraft on runway */
static int cargo_on_runway = 0;          /* Total number of cargo aircraft on runway */
static int emergency_on_runway = 0;      /* Total number of emergency aircraft on runway */
static int aircraft_since_break = 0;     /* Aircraft processed since last controller break */
static int current_direction = NORTH;    /* Current runway direction (NORTH or SOUTH) */
static int consecutive_direction = 0;    /* Consecutive aircraft in current direction */
static int controller_on_break = 0; // 0 = controller is available, 1 = controller is on break*/

/* variables so we know if there are aircrafts waiting for NORTH or SOUTH
so the controller knows whether a switch is needed */
static int waiting_for_north = 0;
static int waiting_for_south = 0;

typedef struct 
{
  int arrival_time;         // time between the arrival of this aircraft and the previous aircraft
  int runway_time;          // time the aircraft needs to spend on the runway
  int aircraft_id;
  int aircraft_type;        // COMMERCIAL, CARGO, or EMERGENCY
  int fuel_reserve;         // Randomly assigned fuel reserve (FUEL_MIN to FUEL_MAX seconds)
  time_t arrival_timestamp; // timestamp when aircraft thread was created
  int fuel_emergency; // 0 = normal, 1 = fuel emergency
} aircraft_info;

// prototypes
void fuel_emergency_enter(aircraft_info *ai);

//queue variables
static aircraft_info* waiting_queue[MAX_QUEUE]; // stores type of aircraft waiting to enter
static int queue_start = 0;
static int queue_end = 0;

/*
 * Function: enqueue_waiting 
 * Parameters: aircraft_info *ai - pointer referencing to the aircraft information struct
 * Returns: void
 * Description: Adds the aircraft type to the waiting queue 
 */
static void enqueue_waiting(aircraft_info *ai)
{
  waiting_queue[queue_end] = ai;
  queue_end = (queue_end + 1) % MAX_QUEUE;
}

/*
 * Function: peek_queue
 * Parameters: none
 * Returns: int
 * Description: Peeks at the front of the waiting queue to determine which aircraft type is next in
 * line to enter the runway 
 */
static aircraft_info* peek_queue()
{
  if (queue_start == queue_end)
  {
    return NULL; // empty queue
  }
  
  return waiting_queue[queue_start];
}

/* 
 * Function: is_in_front
 * Parameters: aircraft_info *ai that references to aircraft info structure
 * Returns: int
 * Description: checks if the given aircraft is at the front 
 */
static int is_in_front(aircraft_info *ai)
{
  return peek_queue() == ai;
}

/*
 * Function: dequeue_waiting
 * Parameters: none
 * Returns: void
 * Description: Removes the aircraft type at the front of the waiting queue
 */
static void dequeue_waiting()
{
  if (queue_start != queue_end)
  {
    queue_start = (queue_start + 1) % MAX_QUEUE;
  }
}

/*
 * Function: remove_from_queue
 * ParametersL ai - pointer to the aircraft_info that we want to remove
 * Returns: void
 * Description: removes the aircraft from the waiting queue if not in front 
 * Note: caller must hold runway_lock */
static void remove_from_queue(aircraft_info *ai)
{
  if (queue_start == queue_end) 
    return; // empty queue

  int i = queue_start;
  int found = 0;

  // find the element
  while (i != queue_end)
  {
    if (waiting_queue[i] == ai)
    {
      found = 1;
      break;
    }
    i = (i + 1) % MAX_QUEUE;
  }

  if (!found) // not found
    return;

  // shift elements after i left by one position
  int read = (i + 1) % MAX_QUEUE;
  int write = i;
  while (read != queue_end)
  {
    waiting_queue[write] = waiting_queue[read];
    write = (write + 1) % MAX_QUEUE;
    read = (read + 1) % MAX_QUEUE;
  }

  // move queue_end back one position
  queue_end = (queue_end - 1 + MAX_QUEUE) % MAX_QUEUE;
}

static int fuel_emergency_waiting()
{
  int i = queue_start;
  while (i != queue_end)
  {
    if (waiting_queue[i]->fuel_emergency)
    {
      return 1;
    }
    i = (i + 1) % MAX_QUEUE;
  }
  return 0;
}

/* 
 * Function: initialize
 * Parameters: 
 *  aircraft_info - pointer to aircraft information structure
 *  filename - input file containing aircraft data
 * Returns: int
 * Description: initializes global synchronization variables, counters,
 *  and loads aircraft information from input file. This function sets up
 *  the simulation before the aircraft threads start
 */
static int initialize(aircraft_info *ai, char *filename) 
{
  aircraft_on_runway    = 0;
  commercial_on_runway  = 0;
  cargo_on_runway       = 0;
  emergency_on_runway   = 0;
  aircraft_since_break  = 0;
  current_direction     = NORTH;
  consecutive_direction = 0;

  /* initialize synchronziation variables */
  pthread_mutex_init(&runway_lock, NULL);
  pthread_cond_init(&empty_runway, NULL);

  /* seed random number generator for fuel reserves */
  srand(time(NULL));

  /* Read in the data file and initialize the aircraft array */
  FILE *fp;

  if((fp=fopen(filename, "r")) == NULL) 
  {
    printf("Cannot open input file %s for reading.\n", filename);
    exit(1);
  }

  int i = 0;
  char line[256];
  while (fgets(line, sizeof(line), fp) && i < MAX_AIRCRAFT) 
  {
    /* Skip comment lines and empty lines */
    if (line[0] == '#' || line[0] == '\n' || line[0] == '\r') {
      continue;
    }
    
    /* Parse the line */
    if (sscanf(line, "%d%d%d", &(ai[i].aircraft_type), &(ai[i].arrival_time), 
               &(ai[i].runway_time)) == 3) {
      /* Assign random fuel reserve between FUEL_MIN and FUEL_MAX */
      ai[i].fuel_reserve = FUEL_MIN + (rand() % (FUEL_MAX - FUEL_MIN + 1));
      i = i + 1;
    }
  }

  fclose(fp);
  return i;
}

/* 
 * Function: take_break
 * Parameters: none
 * Returns: void
 * Description: code executed by the controller to simulate taking a break
 */
__attribute__((unused)) static void take_break() 
{
  printf("The air traffic controller is taking a break now.\n");
  sleep(5);
  assert( aircraft_on_runway == 0 );
  aircraft_since_break = 0;
}

/*
 * Function: switch_direction
 * Parameters: none
 * Return: void
 * Description: switches the runway direction between NORTH and SOUTH
 */
__attribute__((unused)) static void switch_direction()
{
  printf("Switching runway direction from %s to %s\n",
         current_direction == NORTH ? "NORTH" : "SOUTH",
         current_direction == NORTH ? "SOUTH" : "NORTH");
  
  assert( aircraft_on_runway == 0 );  // Runway must be empty to switch
  
  sleep(DIRECTION_SWITCH_TIME);
  
  current_direction = (current_direction == NORTH) ? SOUTH : NORTH;
  consecutive_direction = 0;
  
  printf("Runway direction switched to %s\n",
         current_direction == NORTH ? "NORTH" : "SOUTH");
}

/* 
 * Function: controller_thread
 * Parameters: arg - void pointer, can be NULL
 * Returns: void* 
 * Description: monitors the runway state
 */
void *controller_thread(void *arg) 
{
  // Suppress the warning for now
 (void)arg;

  printf("The air traffic controller arrived and is beginning operations\n");

  /* Loop while waiting for aircraft to arrive. */
  while (1) 
  {
    // lock the runway
    pthread_mutex_lock(&runway_lock); 

    /* after managing 8 aircraft operations (CONTROLLER_LIMIT), take a break */
    if (aircraft_since_break >= CONTROLLER_LIMIT)
    {

      // wait until runway is empty before taking a break
      while (aircraft_on_runway > 0)
      {
        pthread_cond_wait(&empty_runway, &runway_lock);
      }

      printf("Controller taking a break....\n");
      controller_on_break = 1;
      pthread_mutex_unlock(&runway_lock); // unlock while sleeping
      take_break();
      pthread_mutex_lock(&runway_lock); // lock again after break

      // reset the aircraft count and controller
      aircraft_since_break = 0;
      controller_on_break = 0;
      printf("Controller back from break.\n");

      pthread_cond_broadcast(&empty_runway); // wake all waiting aircraft
    }

    /* direction switching -> only consider switching when it is empty and opposite-type waiting */
    if (aircraft_on_runway == 0)
    {
      {
        // switch the direction to the opposite
        if (current_direction == NORTH && waiting_for_south > 0)
        {
          // switch to SOUTH
          pthread_mutex_unlock(&runway_lock);
          switch_direction();
          pthread_mutex_lock(&runway_lock);
          pthread_cond_broadcast(&empty_runway);
        }
        else if (current_direction == SOUTH && waiting_for_north > 0)
        {
          // switch to NORTH
          pthread_mutex_unlock(&runway_lock);
          switch_direction();
          pthread_mutex_lock(&runway_lock);
          pthread_cond_broadcast(&empty_runway);
        }
      }
    }

    pthread_mutex_unlock(&runway_lock); // unlock before sleeping to avoid blocking others
    
    /* Allow thread to be cancelled */
    pthread_testcancel();
    usleep(100000); // 100ms sleep to prevent busy waiting
  }
  pthread_exit(NULL);
}

/*
 * Function: commercial_enter
 * Parameter: arg - pointer to an aircraft_info structure
 * Returns: void
 * Description: Code executed by a commercial aircraft to enter the runway.
*/
void commercial_enter(aircraft_info *arg) 
{
  // Suppress the compiler warning
  (void)arg;

  pthread_mutex_lock(&runway_lock);

  // mark this commercial - it prefers NORTH
  waiting_for_north++;

  // add to queue if not already waiting
  enqueue_waiting(arg);

  /* wait conditions:
   * 1. runway is full (2 max)
   * 2. there's no cargo on runway
   * 3. there's a cargo waiting with higher priority
   * 4. controller is on break
   * 5. current direction is not NORTH
   * 6. fuel emergency waiting
   * 7. 3 consecutive aircrafts using 1 direction = must switch for another direction aircrafts 
  */
  while (aircraft_on_runway >= MAX_RUNWAY_CAPACITY 
        || cargo_on_runway > 0 
        || controller_on_break 
        || current_direction != NORTH 
        || fuel_emergency_waiting()
        || (consecutive_direction >= DIRECTION_LIMIT && waiting_for_south > 0))
  {
    // check fuel
    time_t now = time(NULL);
    if (!arg->fuel_emergency && difftime(now, arg->arrival_timestamp) >= arg->fuel_reserve)
    {
      // declare fuel emergency
      arg->fuel_emergency = 1;
      fuel_emergency_enter(arg);

      // after fuel_emergency_enter, the aircraft has enter so don't have to continue rest
      return;
    }

    pthread_cond_wait(&empty_runway, &runway_lock);
  }

  // aircrafts are now allowed to enter, update the counters and state
  waiting_for_north = waiting_for_north - 1;
  dequeue_waiting();
  aircraft_on_runway    = aircraft_on_runway + 1;
  aircraft_since_break  = aircraft_since_break + 1;
  commercial_on_runway  = commercial_on_runway + 1;
  consecutive_direction = consecutive_direction + 1;

  pthread_mutex_unlock(&runway_lock);
}

/*
 * Function: commercial_enter
 * Parameter: ai - pointer to an aircraft_info structure
 * Returns: void
 * Description: Code executed by a cargo aircraft to enter the runway.
*/
void cargo_enter(aircraft_info *ai) 
{
  (void)ai;

  pthread_mutex_lock(&runway_lock);

  // mark this cargo- it prefers SOUTH
  waiting_for_south++;
  
  // add to waiting queue
  enqueue_waiting(ai);

/* wait conditions:
   * 1. runway is full (2 max)
   * 2. there is no commercial on runway
   * 3. there is a commercial waiting with higher priority
   * 4. controller is on break
   * 5. current direction is not SOUTH
   * 6. fuel emergency waiting
   * 7. 3 consecutive direction go = must switch if there's aircrafts waiting on other direction
  */
 while (aircraft_on_runway >= MAX_RUNWAY_CAPACITY 
    || commercial_on_runway > 0 
    || controller_on_break 
    || current_direction != SOUTH 
    || fuel_emergency_waiting()
    || (consecutive_direction >= DIRECTION_LIMIT && waiting_for_north > 0))
  {
    time_t now = time(NULL);
    if (!ai->fuel_emergency && difftime(now, ai->arrival_timestamp) >= ai->fuel_reserve)
    {
      // declare fuel emergency
      ai->fuel_emergency = 1;
      fuel_emergency_enter(ai);

      // after fuel_emergency_enter, the aircraft has enter so don't have to continue rest
      return;
    }
    
    pthread_cond_wait(&empty_runway, &runway_lock);
  }

  // aircrafts are now allowed to enter, update the counters and state
  waiting_for_south = waiting_for_south - 1;
  dequeue_waiting();
  aircraft_on_runway    = aircraft_on_runway + 1;
  aircraft_since_break  = aircraft_since_break + 1;
  cargo_on_runway       = cargo_on_runway + 1;
  consecutive_direction = consecutive_direction + 1;

  pthread_mutex_unlock(&runway_lock);
}

/*
 * Function: emergency_enter
 * Parameter: ai - pointer to an aircraft_info structure
 * Returns: void
 * Description: Code executed by an emergency aircraft to enter the runway.
*/
void emergency_enter(aircraft_info *ai) 
{
  pthread_mutex_lock(&runway_lock);

  // add to queue
  enqueue_waiting(ai);

  // record absolute deadline for timeout
  struct timespec start_time;
  clock_gettime(CLOCK_REALTIME, &start_time);
  double deadline = start_time.tv_sec + (start_time.tv_nsec / 1e9) + (double)EMERGENCY_TIMEOUT;
  int time_out = 0;
  
  /* if we are at the front AND there is capacity + controller not on break, enter immediately
  o/w if we exceeded timeout, take priority but still wait for next free slot
  o/w wait on condition variable and re-check
  */
  while(1)
  {
    // compute current time and elapsed
    struct timespec now_ts;
    clock_gettime(CLOCK_REALTIME, &now_ts);
    double now = now_ts.tv_sec + (now_ts.tv_nsec / 1e9);

    // check for fuel exhaustion while waiting (fuel emergency overrides normal rotation)
    time_t now_t = time(NULL);
    if (!ai->fuel_emergency && difftime(now_t, ai->arrival_timestamp) >= ai->fuel_reserve)
    {
      ai->fuel_emergency = 1;
      fuel_emergency_enter(ai);
      /* fuel_emergency_enter unlocks runway_lock before returning; this aircraft has entered */
      return;
    }

    // if we are in front of queue, runway has room, and controller not on break = enter
    if (is_in_front(ai) && aircraft_on_runway < MAX_RUNWAY_CAPACITY && !controller_on_break)
    {
      dequeue_waiting(); // ai is in front of queue
      aircraft_on_runway++;
      aircraft_since_break++;
      emergency_on_runway++;
      consecutive_direction++;
      pthread_mutex_unlock(&runway_lock);
      return;
    }

    /* in case that timeout passed, mark time_out and break to wait for next free slot */
    if (!time_out && now >= deadline)
    {
      time_out = 1;
      printf("EMERGENCY aircraft %d reached 30s timeout; will take priority for next slot\n", ai->aircraft_id);
    }

    if (time_out)
    {
      // have priority now (bypasses other aircrafts) now only has to wait for runway slot and controller availability
      while(aircraft_on_runway >= MAX_RUNWAY_CAPACITY || controller_on_break)
      {
        pthread_cond_wait(&empty_runway, &runway_lock);
      }

      // before entering, remove from queue
      remove_from_queue(ai);

      // safe to enter now
      aircraft_on_runway++;
      aircraft_since_break++;
      emergency_on_runway++;
      consecutive_direction++;

      pthread_mutex_unlock(&runway_lock);
      return;

    }

    // not front, not timed out: wait until someone signals
    pthread_cond_wait(&empty_runway, &runway_lock);
  }

  pthread_mutex_unlock(&runway_lock);
}

/*
 * Function: fuel_emergency_enter
 * Parameters: ai - pointer to an aircraft_info structure
 * Returns: void
 * Description: Code executed by an aircraft that's running low on fuel to enter or advance in 
 * priority
 */
void fuel_emergency_enter(aircraft_info *ai)
{
  // assume controller thread already holds runway_lock

  // wait until there's space on runway and controller not on break
  while (aircraft_on_runway >= MAX_RUNWAY_CAPACITY || controller_on_break ||
    (ai->aircraft_type == COMMERCIAL && cargo_on_runway > 0)
    || (ai->aircraft_type == CARGO && commercial_on_runway > 0))
  {
    pthread_cond_wait(&empty_runway, &runway_lock);
  }

  // remove from waiting queue
  remove_from_queue(ai);

  // update counters based on aircraft type
  aircraft_on_runway++;
  aircraft_since_break++;
  consecutive_direction++;

  if (ai->aircraft_type == COMMERCIAL)
  {
    commercial_on_runway++;
  }
  else if (ai->aircraft_type == CARGO)
  {
    cargo_on_runway++;
  }
  else if (ai->aircraft_type == EMERGENCY)
  {
    emergency_on_runway++;
  }

  // mark the aircraft as fuel emergency entered (reset flag)
  ai->fuel_emergency = 0;

  printf(">>> Aircraft %d ENTERS RUNWAY DUE TO FUEL EMERGENCY\n", ai->aircraft_id);
  
  pthread_mutex_unlock(&runway_lock);
}

/* 
 * Function: use_runway
 * Parameters: t - time spent on runway
 * Return: void
 * Description: simulates an aircraft occupying the runway for a specified amount of time t
 */
static void use_runway(int t) 
{
  sleep(t);
}

/*
 * Function: commercial_leave
 * Parameters: none
 * Returns: void
 * Description: Code executed by a commercial aircraft when leaving the runway.. 
 */
static void commercial_leave() 
{
  pthread_mutex_lock(&runway_lock);

  aircraft_on_runway = aircraft_on_runway - 1;
  commercial_on_runway = commercial_on_runway - 1;

  // broadcast so waiting aircrafts can recheck conditions
  pthread_cond_broadcast(&empty_runway);
  pthread_mutex_unlock(&runway_lock);
}

/*
 * Function: cargo_leave
 * Parameters: none
 * Returns: void
 * Description: Code executed by a cargo aircraft when leaving the runway.. 
 */
static void cargo_leave() 
{
  pthread_mutex_lock(&runway_lock);

  aircraft_on_runway = aircraft_on_runway - 1;
  cargo_on_runway = cargo_on_runway - 1;

  // broadcast so waiting aircrafts can recheck conditions
  pthread_cond_broadcast(&empty_runway);
  pthread_mutex_unlock(&runway_lock);
}

/*
 * Function: emergency_leave
 * Parameters: none
 * Returns: void
 * Description: Code executed by an emergency aircraft when leaving the runway. 
 */
static void emergency_leave() 
{
  pthread_mutex_lock(&runway_lock);

  aircraft_on_runway = aircraft_on_runway - 1;
  emergency_on_runway = emergency_on_runway - 1;

  // broadcast so waiting aircrafts can recheck conditions
  pthread_cond_broadcast(&empty_runway);
  pthread_mutex_unlock(&runway_lock);
}

/*
 * Function: commercial_aircraft
 * Parameters: *ai_ptr - pointer to aircraft_info structure (the commercial aircraft)
 * Returns: void* (pthreads)
 * Description: Simulates the behavior of a commercial aircraft thread 
 */
void* commercial_aircraft(void *ai_ptr) 
{
  aircraft_info *ai = (aircraft_info*)ai_ptr;
  
  /* Record arrival time for fuel tracking */
    ai->arrival_timestamp = time(NULL);

  /* Request runway access */
  commercial_enter(ai);

  printf("Commercial aircraft %d (fuel: %ds) is now on the runway (direction: %s)\n", 
         ai->aircraft_id, ai->fuel_reserve,
         current_direction == NORTH ? "NORTH" : "SOUTH");

  assert(aircraft_on_runway <= MAX_RUNWAY_CAPACITY && aircraft_on_runway >= 0);
  assert(commercial_on_runway >= 0 && commercial_on_runway <= MAX_RUNWAY_CAPACITY);
  assert(cargo_on_runway >= 0 && cargo_on_runway <= MAX_RUNWAY_CAPACITY);
  assert(emergency_on_runway >= 0 && emergency_on_runway <= MAX_RUNWAY_CAPACITY);
  assert(cargo_on_runway == 0 ); // Commercial and cargo cannot mix
  
  /* Use runway  --- do not make changes to the 3 lines below*/
  printf("Commercial aircraft %d begins runway operations for %d seconds\n", 
         ai->aircraft_id, ai->runway_time);
  use_runway(ai->runway_time);
  printf("Commercial aircraft %d completes runway operations and prepares to depart\n", 
         ai->aircraft_id);

  /* Leave runway */
  commercial_leave();  

  printf("Commercial aircraft %d has cleared the runway\n", ai->aircraft_id);

  if (!(aircraft_on_runway <= MAX_RUNWAY_CAPACITY && aircraft_on_runway >= 0)) {
    printf("ASSERT FAILURE: aircraft_on_runway=%d (should be 0-%d)\n", aircraft_on_runway, MAX_RUNWAY_CAPACITY);
    printf("Runway state: commercial=%d, cargo=%d, emergency=%d, direction=%s\n", 
           commercial_on_runway, cargo_on_runway, emergency_on_runway,
           current_direction == NORTH ? "NORTH" : "SOUTH");
  }
  assert(aircraft_on_runway <= MAX_RUNWAY_CAPACITY && aircraft_on_runway >= 0);
  assert(commercial_on_runway >= 0 && commercial_on_runway <= MAX_RUNWAY_CAPACITY);
  assert(cargo_on_runway >= 0 && cargo_on_runway <= MAX_RUNWAY_CAPACITY);
  assert(emergency_on_runway >= 0 && emergency_on_runway <= MAX_RUNWAY_CAPACITY);

  pthread_exit(NULL);
}

/*
 * Function: cargo_aircraft
 * Parameters: *ai_ptr - pointer to aircraft_info structure (the cargo aircraft)
 * Returns: void* (pthreads)
 * Description: Simulates the behavior of a cargo aircraft thread 
 */
void* cargo_aircraft(void *ai_ptr) 
{
  aircraft_info *ai = (aircraft_info*)ai_ptr;
  
  /* Record arrival time for fuel tracking */
  ai->arrival_timestamp = time(NULL);

  /* Request runway access */
  cargo_enter(ai);

  printf("Cargo aircraft %d (fuel: %ds) is now on the runway (direction: %s)\n", 
         ai->aircraft_id, ai->fuel_reserve,
         current_direction == NORTH ? "NORTH" : "SOUTH");

  if (!(aircraft_on_runway <= MAX_RUNWAY_CAPACITY && aircraft_on_runway >= 0)) {
    printf("ASSERT FAILURE: aircraft_on_runway=%d (should be 0-%d)\n", aircraft_on_runway, 
            MAX_RUNWAY_CAPACITY);
    printf("Runway state: commercial=%d, cargo=%d, emergency=%d, direction=%s\n", 
           commercial_on_runway, cargo_on_runway, emergency_on_runway,
           current_direction == NORTH ? "NORTH" : "SOUTH");
  }
  assert(aircraft_on_runway <= MAX_RUNWAY_CAPACITY && aircraft_on_runway >= 0);
  assert(commercial_on_runway >= 0 && commercial_on_runway <= MAX_RUNWAY_CAPACITY);
  assert(cargo_on_runway >= 0 && cargo_on_runway <= MAX_RUNWAY_CAPACITY);
  assert(emergency_on_runway >= 0 && emergency_on_runway <= MAX_RUNWAY_CAPACITY);
  assert(commercial_on_runway == 0 ); 

  printf("Cargo aircraft %d begins runway operations for %d seconds\n", 
         ai->aircraft_id, ai->runway_time);
  use_runway(ai->runway_time);
  printf("Cargo aircraft %d completes runway operations and prepares to depart\n", 
         ai->aircraft_id);

  /* Leave runway */
  cargo_leave();        

  printf("Cargo aircraft %d has cleared the runway\n", ai->aircraft_id);

  if (!(aircraft_on_runway <= MAX_RUNWAY_CAPACITY && aircraft_on_runway >= 0)) {
    printf("ASSERT FAILURE: aircraft_on_runway=%d (should be 0-%d)\n", 
           aircraft_on_runway, MAX_RUNWAY_CAPACITY);
    printf("Runway state: commercial=%d, cargo=%d, emergency=%d, direction=%s\n", 
           commercial_on_runway, cargo_on_runway, emergency_on_runway,
           current_direction == NORTH ? "NORTH" : "SOUTH");
  }
  assert(aircraft_on_runway <= MAX_RUNWAY_CAPACITY && aircraft_on_runway >= 0);
  assert(commercial_on_runway >= 0 && commercial_on_runway <= MAX_RUNWAY_CAPACITY);
  assert(cargo_on_runway >= 0 && cargo_on_runway <= MAX_RUNWAY_CAPACITY);
  assert(emergency_on_runway >= 0 && emergency_on_runway <= MAX_RUNWAY_CAPACITY);

  pthread_exit(NULL);
}

/*
 * Function: emergency_aircraft
 * Parameters: *ai_ptr - pointer to aircraft_info structure (the emergency aircraft)
 * Returns: void* (pthreads)
 * Description: Simulates the behavior of an emergency aircraft thread 
 */
void* emergency_aircraft(void *ai_ptr) 
{
  aircraft_info *ai = (aircraft_info*)ai_ptr;
  
  /* Record arrival time for fuel and emergency timeout tracking */
  ai->arrival_timestamp = time(NULL);

  /* Request runway access */
  emergency_enter(ai);

  printf("EMERGENCY aircraft %d (fuel: %ds) is now on the runway (direction: %s)\n", 
         ai->aircraft_id, ai->fuel_reserve,
         current_direction == NORTH ? "NORTH" : "SOUTH");

  if (!(aircraft_on_runway <= MAX_RUNWAY_CAPACITY && aircraft_on_runway >= 0)) {
    printf("ASSERT FAILURE: aircraft_on_runway=%d (should be 0-%d)\n", aircraft_on_runway, 
            MAX_RUNWAY_CAPACITY);
    printf("Runway state: commercial=%d, cargo=%d, emergency=%d, direction=%s\n", 
           commercial_on_runway, cargo_on_runway, emergency_on_runway,
           current_direction == NORTH ? "NORTH" : "SOUTH");
  }
  assert(aircraft_on_runway <= MAX_RUNWAY_CAPACITY && aircraft_on_runway >= 0);
  assert(commercial_on_runway >= 0 && commercial_on_runway <= MAX_RUNWAY_CAPACITY);
  assert(cargo_on_runway >= 0 && cargo_on_runway <= MAX_RUNWAY_CAPACITY);
  assert(emergency_on_runway >= 0 && emergency_on_runway <= MAX_RUNWAY_CAPACITY);

  printf("EMERGENCY aircraft %d begins runway operations for %d seconds\n", 
         ai->aircraft_id, ai->runway_time);
  use_runway(ai->runway_time);
  printf("EMERGENCY aircraft %d completes runway operations and prepares to depart\n", 
         ai->aircraft_id);

  /* Leave runway */
  emergency_leave();        

  printf("EMERGENCY aircraft %d has cleared the runway\n", ai->aircraft_id);

  if (!(aircraft_on_runway <= MAX_RUNWAY_CAPACITY && aircraft_on_runway >= 0)) {
    printf("ASSERT FAILURE: aircraft_on_runway=%d (should be 0-%d)\n", 
           aircraft_on_runway, MAX_RUNWAY_CAPACITY);
    printf("Runway state: commercial=%d, cargo=%d, emergency=%d, direction=%s\n", 
           commercial_on_runway, cargo_on_runway, emergency_on_runway,
           current_direction == NORTH ? "NORTH" : "SOUTH");
  }
  assert(aircraft_on_runway <= MAX_RUNWAY_CAPACITY && aircraft_on_runway >= 0);
  assert(commercial_on_runway >= 0 && commercial_on_runway <= MAX_RUNWAY_CAPACITY);
  assert(cargo_on_runway >= 0 && cargo_on_runway <= MAX_RUNWAY_CAPACITY);
  assert(emergency_on_runway >= 0 && emergency_on_runway <= MAX_RUNWAY_CAPACITY);

  pthread_exit(NULL);
}

/* Main function sets up simulation and prints report at the end.
 * GUID: 355F4066-DA3E-4F74-9656-EF8097FBC985
 */
int main(int nargs, char **args) 
{
  int i;
  int result;
  int num_aircraft;
  void *status;
  pthread_t controller_tid; // thread ID for controller
  pthread_t aircraft_tid[MAX_AIRCRAFT]; // array of thread IDs for each aircraft
  aircraft_info ai[MAX_AIRCRAFT]; // array of structs holding aircraft info

  if (nargs != 2) 
  {
    printf("Usage: runway <name of inputfile>\n");
    return EINVAL;
  }

  num_aircraft = initialize(ai, args[1]); // initialize simulation
  if (num_aircraft > MAX_AIRCRAFT || num_aircraft <= 0) 
  {
    printf("Error:  Bad number of aircraft threads. "
           "Maybe there was a problem with your input file?\n");
    return 1;
  }

  printf("Starting runway simulation with %d aircraft ...\n", num_aircraft);

  // start the controller thread
  result = pthread_create(&controller_tid, NULL, controller_thread, NULL);

  if (result) 
  {
    printf("runway:  pthread_create failed for controller: %s\n", strerror(result));
    exit(1);
  }

  // create aircraft threads
  for (i = 0; i < num_aircraft; i++) 
  {
    ai[i].aircraft_id = i;
    sleep(ai[i].arrival_time);
                
    if (ai[i].aircraft_type == COMMERCIAL)
    {
      result = pthread_create(&aircraft_tid[i], NULL, commercial_aircraft, 
                             (void *)&ai[i]);
    }
    else if (ai[i].aircraft_type == CARGO)
    {
      result = pthread_create(&aircraft_tid[i], NULL, cargo_aircraft, 
                             (void *)&ai[i]);
    }
    else 
    {
      result = pthread_create(&aircraft_tid[i], NULL, emergency_aircraft, 
                             (void *)&ai[i]);
    }

    if (result) 
    {
      printf("runway: pthread_create failed for aircraft %d: %s\n", 
            i, strerror(result));
      exit(1);
    }
  }

  /* wait for all aircraft threads to finish */
  // this ensures all aircrafts complete before ending simulation
  for (i = 0; i < num_aircraft; i++) 
  {
    pthread_join(aircraft_tid[i], &status);
  }

  /* tell the controller to finish. */
  pthread_cancel(controller_tid);
  pthread_join(controller_tid, &status);

  printf("Runway simulation done.\n");

  return 0;
}
