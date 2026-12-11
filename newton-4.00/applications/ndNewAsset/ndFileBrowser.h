/* Copyright (c) <2003-2022> <Newton Game Dynamics>
* 
* This software is provided 'as-is', without any express or implied
* warranty. In no event will the authors be held liable for any damages
* arising from the use of this software.
* 
* Permission is granted to anyone to use this software for any purpose,
* including commercial applications, and to alter it and redistribute it
* freely
*/


#ifndef D_FILE_BROWSER_H_
#define D_FILE_BROWSER_H_


bool ndGetLoadFileName(char* const fileName, int maxSize);
bool ndGetSaveFileName(char* const fileName, int maxSize);

bool ndGetImportFbxFileName(char* const fileName, int maxSize);
bool ndGetImportUsdFileName(char* const fileName, int maxSize);
bool ndGetImportUrdfFileName(char* const fileName, int maxSize);

bool ndGetExportFbxFileName(char* const fileName, int maxSize);
bool ndGetExportUrdaFileName(char* const fileName, int maxSize);

bool ndGetWorkingFileName(const char* const basePath, char* const name, int maxSize);


#endif 

