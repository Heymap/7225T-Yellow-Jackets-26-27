#include "vex.h"

//
//Brain screen is 480xfull_yscreen pxls.
//Origin (0,0) = Top Left;
//(480, full_yscreen) = Bottom Right;
//Coloums && Rows = By 10s;
//

int full_xscreen = 480;
int full_yscreen = 240;

int half_xscreen = full_xscreen / 2;
int half_yscreen = full_yscreen / 2;

int first_xhalf = half_xscreen / 2;
int second_xhalf = half_xscreen + half_xscreen / 2;

int first_yhalf = half_yscreen / 2;
int second_yhalf = half_yscreen + half_yscreen / 2;

int above_info = full_yscreen - 140;
int middle_info = full_yscreen - 120;
int below_info = full_yscreen - 80;

bool main_menu      = true;
bool left_pressed   = false;
bool right_pressed  = false;
bool skills_pressed = false;
bool elims_pressed  = false;


extern int current_auton;
extern bool auton_started;
//bool auton_started = false;


int auton_menu(){
  //while (main_menu){
    Brain.Screen.setPenColor(white);
    //Draws a line at the top of screen
    Brain.Screen.drawLine(0, 0, 480, 0);
    //Splits the screen at the middle with a line
    Brain.Screen.drawLine(half_xscreen, 0, half_xscreen, above_info);

    Brain.Screen.setPenWidth(5);
    Brain.Screen.setPenColor(red);
    Brain.Screen.printAt(100, first_yhalf, "Front");
    Brain.Screen.printAt(340, first_yhalf, "Side");

    Brain.Screen.setPenColor(white);
    //Draws a line to seperate the top buttons and the info section
    Brain.Screen.drawLine(0, above_info, 480, above_info);


    //Draws a line to seperate the info from the others section
    Brain.Screen.drawLine(0, below_info, 480, below_info);

    Brain.Screen.setPenColor(red);
    Brain.Screen.printAt(100, second_yhalf, "Skills");
    Brain.Screen.printAt(340, second_yhalf, "ELIMS");
 
    while (1){
      //Prints all the info around the middle
    Brain.Screen.setPenColor(white);
    Brain.Screen.printAt(2, middle_info, "Battery =");
    Brain.Screen.printAt(100, middle_info, "%d", Brain.Battery.capacity());
    //Brain.Screen.printAt(10, middle_info + 20, "%f", Odom.Xposition());
    Brain.Screen.printAt(2, middle_info + 20, "Theta =");
      Brain.Screen.printAt(80, middle_info + 20, "%f", chassis.get_absolute_theta());
    Brain.Screen.printAt(half_xscreen, middle_info, "Auto =");
      Brain.Screen.printAt(half_xscreen + 80, middle_info, "%d", current_auton);
    Brain.Screen.printAt(half_xscreen, middle_info + 20, "X:");
      Brain.Screen.printAt(half_xscreen + 20, middle_info + 20, "%f", chassis.get_ForwardTracker_position());
    Brain.Screen.printAt(half_xscreen + 80, middle_info + 20, "Y:");
      Brain.Screen.printAt(half_xscreen + 100, middle_info + 20, "3");

      if(current_auton == 3 || (Brain.Screen.xPosition() > half_xscreen &&
      Brain.Screen.yPosition() > below_info)){
          current_auton = 3;
          Brain.Screen.setPenColor(green);
          Brain.Screen.setPenWidth(5);
          Brain.Screen.printAt(340, second_yhalf, "ELIMS");
          left_pressed   = false;
          right_pressed  = false;
          elims_pressed  = true;
          skills_pressed = false;
          main_menu      = true;
      }

      if(current_auton == 2 || (Brain.Screen.xPosition() < half_xscreen &&
        Brain.Screen.yPosition() > below_info)){
          current_auton = 2;
          Brain.Screen.setPenColor(green);
          Brain.Screen.setPenWidth(5);
          Brain.Screen.printAt(100, second_yhalf, "Skills");
          left_pressed   = false;
          right_pressed  = false;
          elims_pressed  = false;
          skills_pressed = true;
          main_menu      = true;
      }
    //}
    
    if(current_auton == 0 || (Brain.Screen.xPosition() < half_xscreen &&
      Brain.Screen.yPosition() < above_info)){
        current_auton = 0;
        left_pressed   = true;
        right_pressed  = false;
        elims_pressed  = false;
        skills_pressed = false;
        main_menu      = false;
        Brain.Screen.setPenColor(green);
        Brain.Screen.setPenWidth(5);
        Brain.Screen.printAt(100, first_yhalf, "Front");
    }

    if(current_auton == 1 || (Brain.Screen.xPosition() > half_xscreen &&
      Brain.Screen.yPosition() < above_info)){
        current_auton = 1;
        left_pressed   = false;
        right_pressed  = true;
        elims_pressed  = false;
        skills_pressed = false;
        main_menu      = false;
        Brain.Screen.setPenColor(green);
        Brain.Screen.setPenWidth(5);
        Brain.Screen.printAt(340, first_yhalf, "Side");
        //while(!main_menu){
          //Brain.Screen.printAt(first_xhalf, 30, "RED");
        //}

    }

    wait(50, msec);
  }
  return current_auton;
}