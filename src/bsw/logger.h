/*
 *  Code from crengineering
 *  Last modified: 02.12.2026
 *  Last Modified by: crengineering
 */

#ifndef LOGGER_H
#define LOGGER_H

/******************************************************************************/
/*----------------------------------Includes----------------------------------*/
/******************************************************************************/

#include "Ifx_Types.h"

/******************************************************************************/
/*-----------------------------Data Structures--------------------------------*/
/******************************************************************************/
typedef enum
{
    CATEGORY_INFO,
    CATEGORY_SENSOR,
    CATEGORY_COMMUNICATION
}category_t;

typedef enum
{
    SEVERITY_NONE,
    SEVERITY_LOW,
    SEVERITY_HIGH
}severity_t;

typedef struct
{
    category_t category;
    severity_t severity;
    const char*  message;
}logger;
/******************************************************************************/
/*-------------------------Global Function Prototypes-------------------------*/
/******************************************************************************/
void log_event(logger log);
#endif /* LOGGER_H */
