/*
 *  Code from crengineering
 *  Last modified: 02.12.2026
 *  Last Modified by: crengineering
 */

/******************************************************************************/
/*----------------------------------Includes----------------------------------*/
/******************************************************************************/
#include "logger.h"
#include "Uart.h"
/******************************************************************************/
/*-----------------------------------Defines----------------------------------*/
/******************************************************************************/

/******************************************************************************/
/*----------------------------------Variables---------------------------------*/
/******************************************************************************/
void print_category(category_t category);
void print_severity(severity_t severity);
/******************************************************************************/
/*--------------------------Local Function Implementations--------------------*/
/******************************************************************************/
void print_category(category_t category){
    switch(category)
    {
        case CATEGORY_INFO:
            Uart_print("[INFO]");
            break;
        case CATEGORY_SENSOR:
            Uart_print("[SENSOR]");
            break;
        case CATEGORY_COMMUNICATION:
            Uart_print("[COMMUNICATION]");
            break;
        default:
            break;
    }
}

void print_severity(severity_t severity){
    switch(severity)
    {
        case SEVERITY_NONE:
            Uart_print("[NONE]");
            break;
        case SEVERITY_LOW:
            Uart_print("[LOW]");
            break;
        case SEVERITY_HIGH:
            Uart_print("[HIGH]");
            break;
        default:
            break;
    }
}

void log_event(logger log){
    print_category(log.category);
    print_severity(log.severity);
    Uart_println(log.message);
}

