#include <stdio.h>
#include <stdlib.h>
#include <pthread.h>
#include <semaphore.h>
#include <unistd.h>
#include <sys/time.h>
#include "common.h"

// directions
#define NORTH '^'
#define SOUTH 'v'
#define EAST '>'
#define WEST '<'

// timing in seconds
#define ARRIVAL_TIME 2
#define LEFT_TURN_TIME 5
#define STRAIGHT_TIME 4
#define RIGHT_TURN_TIME 3

//quadrant mutex
pthread_mutex_t quad_NW; //northwest quadrant (mutex 0)
pthread_mutex_t quad_NE; //northeast quadrant (mutex 1)
pthread_mutex_t quad_SW; //southwest quadrant (mutex 2)
pthread_mutex_t quad_SE; //southeast quadrant (mutex 3)

//head of line locks
pthread_mutex_t lock_N;  //queue for north stop sign
pthread_mutex_t lock_S;  //queue for south stop sign
pthread_mutex_t lock_E;  //queue for east stop sign
pthread_mutex_t lock_W;  //queue for west stop sign

//semaphores for arrival order coordination
sem_t arrival_sem;  //controls the arrival tracking
int arrival_counter = 0;  //global arrival order
int car_arrival_order[100];  //stores the arrival order for each car. The index = car_id
int cars_currently_crossing[100];  //tracks which cars are corssing
char car_directions_from[100];  //stores cars original direciton
char car_directions_to[100];  //stores cars target direction
//allows multiple cars to wake up once the intersection clears
pthread_mutex_t crossing_mutex;
pthread_cond_t crossing_cond;

// for car directions
typedef struct _directions {
    char dir_original;
    char dir_target;
} directions;

// data structure for each car
typedef struct _car_info {
    int car_id;
    double arrival_time;
    directions dir;
} car_info;

void get_quadrants(char from, char to, int* quadrants){
    
//initialize quadrants to 0
quadrants[0] = 0;
quadrants[1] = 0;
quadrants[2] = 0;
quadrants[3] = 0;

//right turn needs one quadrant to turn
if(from == NORTH && to == EAST){
    quadrants[3] = 1; //SE quadrant
}
else if(from == EAST && to == SOUTH){
    quadrants[2] = 1; //SW quadrant
}
else if(from == SOUTH && to == WEST){
    quadrants[0] = 1; //NW quadrant
}
else if(from == WEST && to ==NORTH){
    quadrants[1] = 1; //NE quadrant
}


//going straight needs two quadrants
else if(from == NORTH && to == NORTH){
    quadrants[1] = 1;  //NE quadrant
    quadrants[3] = 1;  //SE quadrant
}
else if(from == SOUTH && to == SOUTH){
    quadrants[0] = 1;  //NW quadrant
    quadrants[2] = 1;  //SW quadrant
}
else if(from == EAST && to == EAST){
    quadrants[2] = 1;  //SW quadrant
    quadrants[3] = 1;  //SE quadrant
}
else if(from == WEST && to == WEST){
    quadrants[0] = 1;  //NW quadrant
    quadrants[1] = 1;  //NE quadrant
}


//making a left turn needs 3 quadrants
else if (from == NORTH && to == WEST) {
        quadrants[0] = 1;  // NW quadrant
        quadrants[1] = 1;  // NE quadrant
        quadrants[3] = 1;  // SE quadrant
    }
    else if (from == EAST && to == NORTH) {
        quadrants[1] = 1;  // NE quadrant
        quadrants[2] = 1;  // SW quadrant
        quadrants[3] = 1;  // SE quadrant
    }
    else if (from == SOUTH && to == EAST) {
        quadrants[0] = 1;  // NW quadrant
        quadrants[2] = 1;  // SW quadrant
        quadrants[3] = 1;  // SE quadrant
    }
    else if (from == WEST && to == SOUTH) {
        quadrants[0] = 1;  // NW quadrant
        quadrants[1] = 1;  // NE quadrant
        quadrants[2] = 1;  // SW quadrant
    }
}

//gets current time since program started. NOTE: I did search up how to do this from geeksforgeeks since i didnt know how to implement the time
double get_current_time() {
    struct timeval tv;
    gettimeofday(&tv, NULL);
    static double start_time = 0;
    
    if (start_time == 0) {
        start_time = tv.tv_sec + tv.tv_usec / 1000000.0;
    }
    
    double current = tv.tv_sec + tv.tv_usec / 1000000.0;
    return current - start_time;
}


//when the car arrives at the intersection
void ArriveIntersection(car_info* car){
double arrival = get_current_time();
 printf("Time %.1f: Car %d (%c %c) arriving\n", 
            arrival, car->car_id, car->dir.dir_original, car->dir.dir_target);

    //stoppinig at the intersection for 2 seconds
    usleep(ARRIVAL_TIME * 1000000);
    
    //recording the arrival time
    sem_wait(&arrival_sem);  //locking the arrival counter
    arrival_counter++;  //safely increment
    car_arrival_order[car->car_id] = arrival_counter;
    int my_arrival_number = arrival_counter;
    cars_currently_crossing[car->car_id] = 1;
    car_directions_from[car->car_id] = car->dir.dir_original;  //store direction
    car_directions_to[car->car_id] = car->dir.dir_target;      //store direction
    sem_post(&arrival_sem);  //unlocking the arrival counter

    //acquiring the head of line lock for the cars direction
    pthread_mutex_t* my_direction_lock = NULL;

    if (car->dir.dir_original == NORTH) {
        my_direction_lock = &lock_N;  //lock for north direction
    } else if (car->dir.dir_original == SOUTH) {
        my_direction_lock = &lock_S;  //lock for south direction
    } else if (car->dir.dir_original == EAST) {
        my_direction_lock = &lock_E;  //lock for east direction
    } else if (car->dir.dir_original == WEST) {
        my_direction_lock = &lock_W;  //lock for west direction
    }
    
    pthread_mutex_lock(my_direction_lock); 

    int my_quads[4];
    get_quadrants(car->dir.dir_original, car->dir.dir_target, my_quads);
    
    pthread_mutex_lock(&crossing_mutex);
    
    //waiting until no earlier cars are using quadrants we need
    int waiting = 1;
    while (waiting) {
        waiting = 0;
        
        // check for conflicting earlier cars
        for (int i = 1; i <= 8; i++) {
            if (i == car->car_id) continue;
            
            //check if the car arrived before us and is still crossing
            if (car_arrival_order[i] > 0 && 
                car_arrival_order[i] < my_arrival_number &&
                cars_currently_crossing[i] == 1) {
                
                // see what quadrant they need
                int their_quads[4];
                get_quadrants(car_directions_from[i], car_directions_to[i], their_quads);
                
                //check if there is a conflict if they need the same quadrant
                for (int q = 0; q < 4; q++) {
                    if (my_quads[q] && their_quads[q]) {
                        waiting = 1;
                        break;
                    }
                }
                
                if (waiting) break;
            }
        }
        
        if (waiting) {
            // wait on condition variable
            pthread_cond_wait(&crossing_cond, &crossing_mutex);
        }
    }
    
    pthread_mutex_unlock(&crossing_mutex);

}

//when the car crosses the intersection
void CrossIntersection(car_info* car){

        //find out which quadrant the car needs
        int required_quads[4];  //NW, NE, SW, SE
        get_quadrants(car->dir.dir_original, car->dir.dir_target, required_quads);

        //get all the quadrent locks we need
        if (required_quads[0]) pthread_mutex_lock(&quad_NW);  //locking NW quadrant
        if (required_quads[1]) pthread_mutex_lock(&quad_NE);  //locking NE quadrant
        if (required_quads[2]) pthread_mutex_lock(&quad_SW);  //locking SW quadrant
        if (required_quads[3]) pthread_mutex_lock(&quad_SE);  //locking SE quadrant

        double crossing_start = get_current_time();
        printf("Time %.1f: Car %d (%c %c) crossing\n",
           crossing_start, car->car_id, car->dir.dir_original, car->dir.dir_target);

        //releasing the head of line lock so the next car can start processing
        pthread_mutex_t* my_direction_lock = NULL;
        if (car->dir.dir_original == NORTH) {
            my_direction_lock = &lock_N;
        } else if (car->dir.dir_original == SOUTH) {
            my_direction_lock = &lock_S;
        } else if (car->dir.dir_original == EAST) {
            my_direction_lock = &lock_E;
        } else if (car->dir.dir_original == WEST) {
            my_direction_lock = &lock_W;
        }
    pthread_mutex_unlock(my_direction_lock);  //unlocking the mutex

    //now we want to actually cross the intersection 
    int crossing_time = 0;
    if(car->dir.dir_original == car->dir.dir_target){  //if it is going straight
        crossing_time = STRAIGHT_TIME; //4 seconds
    }
    //checls if it is a right turn
    else if((car->dir.dir_original == NORTH && car->dir.dir_target == EAST) ||
            (car->dir.dir_original == EAST && car->dir.dir_target == SOUTH) ||
            (car->dir.dir_original == SOUTH && car->dir.dir_target == WEST) ||
            (car->dir.dir_original == WEST && car->dir.dir_target == NORTH)) {
            crossing_time = RIGHT_TURN_TIME;  // 3 seconds
    }
    else{
        //if the car isnt going straight or right, then its going left
        crossing_time = LEFT_TURN_TIME; //5 seconds
}
    Spin(crossing_time); //using the spin function from common.h that was provided to us
}

//when the car exits the intersection
void ExitIntersection(car_info* car){
    double exit_time = get_current_time();
   printf("Time %.1f: Car %d (%c %c) exiting\n",
           exit_time, car->car_id, car->dir.dir_original, car->dir.dir_target);
     
        // Mark this car as done crossing
        sem_wait(&arrival_sem);
        cars_currently_crossing[car->car_id] = 0;
        sem_post(&arrival_sem);

        //which quadrant was the car using
        int required_quads[4];  //NW, NE, SW, SE
        get_quadrants(car->dir.dir_original, car->dir.dir_target, required_quads);

        //release the quadrant locks
        if(required_quads[3]){
            pthread_mutex_unlock(&quad_SE);
        }
        if(required_quads[2]){
            pthread_mutex_unlock(&quad_SW);
        }
        if(required_quads[1]){
            pthread_mutex_unlock(&quad_NE);
        }
        if(required_quads[0]){
            pthread_mutex_unlock(&quad_NW);
        }
          
    //wake up all waiting cars
    pthread_mutex_lock(&crossing_mutex);
    pthread_cond_broadcast(&crossing_cond);
    pthread_mutex_unlock(&crossing_mutex);
}


//what each car thread executes
void* Car(void* arg){
    car_info* car = (car_info*)arg;

    //wait until arrival time
    usleep((unsigned int)(car->arrival_time * 1000000));

    //execute the three stages
    ArriveIntersection(car);
    CrossIntersection(car);
    ExitIntersection(car);
    return NULL;
}


int main(){

    printf("Traffic Control System Starting...\n");

    //initializing all quadrant mutexes
    pthread_mutex_init(&quad_NW, NULL);
    pthread_mutex_init(&quad_NE, NULL);
    pthread_mutex_init(&quad_SW, NULL);
    pthread_mutex_init(&quad_SE, NULL);

    //initialize the head of line mutexes
    pthread_mutex_init(&lock_N, NULL);
    pthread_mutex_init(&lock_S, NULL);
    pthread_mutex_init(&lock_E, NULL);
    pthread_mutex_init(&lock_W, NULL);
    pthread_mutex_init(&crossing_mutex, NULL);
    pthread_cond_init(&crossing_cond, NULL);

    //initializes the semaphore for arrival order tracking
    sem_init(&arrival_sem, 0, 1);  //binary semaphore; kind of acts like a mutex

    for(int i = 0; i < 100; i++){
        cars_currently_crossing[i] = 0;
        car_directions_from[i] = 0;
        car_directions_to[i] = 0;
    }

    //car data to test the code
    car_info cars[8];
    pthread_t threads[8];
    
    // Car 1: arrival=1.1, from=N, to=N
    cars[0].car_id = 1;
    cars[0].arrival_time = 1.1;
    cars[0].dir.dir_original = NORTH;
    cars[0].dir.dir_target = NORTH;
    
    // Car 2: arrival=2.2, from=N, to=N
    cars[1].car_id = 2;
    cars[1].arrival_time = 2.2;
    cars[1].dir.dir_original = NORTH;
    cars[1].dir.dir_target = NORTH;
    
    // Car 3: arrival=3.3, from=N, to=W
    cars[2].car_id = 3;
    cars[2].arrival_time = 3.3;
    cars[2].dir.dir_original = NORTH;
    cars[2].dir.dir_target = WEST;
    
    // Car 4: arrival=4.4, from=S, to=S
    cars[3].car_id = 4;
    cars[3].arrival_time = 4.4;
    cars[3].dir.dir_original = SOUTH;
    cars[3].dir.dir_target = SOUTH;
    
    // Car 5: arrival=5.5, from=S, to=E
    cars[4].car_id = 5;
    cars[4].arrival_time = 5.5;
    cars[4].dir.dir_original = SOUTH;
    cars[4].dir.dir_target = EAST;
    
    // Car 6: arrival=6.6, from=N, to=N
    cars[5].car_id = 6;
    cars[5].arrival_time = 6.6;
    cars[5].dir.dir_original = NORTH;
    cars[5].dir.dir_target = NORTH;
    
    // Car 7: arrival=7.7, from=E, to=N
    cars[6].car_id = 7;
    cars[6].arrival_time = 7.7;
    cars[6].dir.dir_original = EAST;
    cars[6].dir.dir_target = NORTH;
    
    // Car 8: arrival=8.8, from=W, to=N
    cars[7].car_id = 8;
    cars[7].arrival_time = 8.8;
    cars[7].dir.dir_original = WEST;
    cars[7].dir.dir_target = NORTH;
    
    // create all car threads
    for (int i = 0; i < 8; i++) {
        pthread_create(&threads[i], NULL, Car, &cars[i]);
    }
    
    //wait for all cars to finish
    for (int i = 0; i < 8; i++) {
        pthread_join(threads[i], NULL);
    }


    //cleaning up the mutexes
    pthread_mutex_destroy(&quad_NW);
    pthread_mutex_destroy(&quad_NE);
    pthread_mutex_destroy(&quad_SW);
    pthread_mutex_destroy(&quad_SE);
    pthread_mutex_destroy(&lock_N);
    pthread_mutex_destroy(&lock_S);
    pthread_mutex_destroy(&lock_E);
    pthread_mutex_destroy(&lock_W);
    pthread_mutex_destroy(&crossing_mutex);
    pthread_cond_destroy(&crossing_cond);

    sem_destroy(&arrival_sem);  //cleans up the semaphore

    printf("Everyone has crossed. The simulation is done\n");
    return 0;
}