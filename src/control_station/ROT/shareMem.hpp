#ifndef SHAREMEM
#define SHAREMEM

#include "Windows.h"
#include "string"

namespace meco  //meco = memory comunication
{
    enum MemCommand {
        updateINI = 1,
        closeNDI,
        queryPixel,
        sleepThread,
    };
}

enum MemElements {
    TAR_START_REF = 0,
    TAR_END_REF = 3,
    PLAT_SELF_REF = 6,
    PLAT_START_REF = 9,
    PLAT_END_REF = 12,
    PROBE_CUR_REF = 15,
    PROBE_ORG_REF = 18,
    TAR_START_PLAT = 21,
    TAR_END_PLAT = 24,
    QPLAT_SELF_REF = 27,
    QPROBE_CUR_REF = 31,
    QPROBE_ORG_REF = 35,
    SEC_PROBE_CUR_REF = 39, //SEC = second
    SEC_PROBE_ORG_REF = 42,
    SEC_QPROBE_CUR_REF = 45,
    SEC_QPROBE_ORG_REF = 49,
    SEC_PROBE_STATE = 53,
    THI_PROBE_CUR_REF = 54, //THI = third
    THI_PROBE_ORG_REF = 57,
    THI_QPROBE_CUR_REF = 60,
    THI_QPROBE_ORG_REF = 64,
    THI_PROBE_STATE = 68,
    SEC_PLAT_CUR_REF = 69,
    SEC_PLAT_ORG_REF = 72,
    SEC_QPLAT_CUR_REF = 75,
    SEC_QPLAT_ORG_REF = 79,
    SEC_PLAT_STATE = 83,
    THI_PLAT_CUR_REF = 84,
    THI_PLAT_ORG_REF = 87,
    THI_QPLAT_CUR_REF = 90,
    THI_QPLAT_ORG_REF = 94,
    THI_PLAT_STATE = 98,
    REF_CUR_SEVEN = 99,
    REF_ORG_SEVEN = 106,
    PROBE_CUR_VIRTUAL = 113,
    STATE_SIGNAL_IMAGE = 120,
    STATE_SIGNAL_FORCE = 123,
    STATE_SIGNAL_TORQUE = 126,
    STRAY_FIRST_POINT = 129,
    STRAY_SECOND_POINT = 132,
    STRAY_WORK_STATE = 135,
    WAITING_MEM_STATE = 136, //在不同的程序中通信(meco::MemCommand)
    STEWART_SYS_STATE = 137,
    SINGLE_MOTOR_DIR = 138,
    SINGLE_MOTOR_POS = 139,
    UR_CURRENT_POSITION = 140,
    UR_CURRENT_SPEED = 143,
    UR_JOINT_CURRENT = 146, //6 spaces
    UR_END_FORCE = 152, //3 spaces
    UR_END_TORQUE = 155,
    UR_QUERY_STATE = 158, //0: no query, 1: query
    UR_QUERY_POSITION = 159,
    UR_QUERY_RESULT = 162, //返回stereo灰度值
    SLEEP_MEM_THREAD = 163,
    UR_LINEAR_MOMENTUM = 164,
};

template <typename T> //ATTENSION: class templates can only be implemented in *.h
class RLMemory //Therefore, its *.h is often written as *.hpp(*.h + *.cpp)
{
public:
    //此类用于实现 进程间通信Interprocess Communication(IPC)
    explicit RLMemory()
    {
        pBuffer = NULL;
        m_mapping = NULL;
        m_bCreate = false;
        m_maxSize = 0;
    }

public:
    //此函数用于停止映射
    void releaseShareMemory()
    {
        UnmapViewOfFile(pBuffer); //release mapping
        if (m_mapping != NULL)
            CloseHandle(m_mapping); //delete handle for share memory
        pBuffer = NULL;
        m_mapping = NULL;
        m_bCreate = false;
        m_maxSize = 0;
    }

    //此函数用于创建或开始映射
    bool enterShareMemory(std::string name, int size)
    {
        if (size < 1 || size > 1024) return false;
        m_name = name; //record the share name
        releaseShareMemory(); //防止内存泄漏
        m_mapping = OpenFileMappingA(FILE_MAP_ALL_ACCESS, 0, m_name.c_str());
        if (m_mapping == NULL)
        {
            DWORD length = size*sizeof(T); //data length for memory
            m_mapping = CreateFileMappingA(INVALID_HANDLE_VALUE, 0, PAGE_READWRITE, 0, length+1, m_name.c_str());
        }
        m_bCreate = true;
        m_maxSize = size;
        return true;
    }

    //这个函数用于将数据写入共享内存
    void writeDataIntoMemory(T *input, int ID, int length)
    {
        if (!m_bCreate || length < 1) return; //no share memory exists
        if (ID < 0 || ID+length > m_maxSize) return;
        pBuffer = MapViewOfFile(m_mapping, FILE_MAP_ALL_ACCESS, 0, 0, 0); //get the share position
        T *temp = (T*)pBuffer; //convert data into templet type
        for (int i = 0; i < length; ++i)
        {
            if (input != NULL)
                *(temp+ID+i) = *(input+i); //write data into memory
            else *(temp+ID+i) = 0;
        }
    }

    //这个函数用于将数据写入共享内存
    void writeDataIntoMemory(T input, int ID)
    {
        if (!m_bCreate) return; //no share memory exists
        if (ID < 0 || ID > m_maxSize-1) return;
        pBuffer = MapViewOfFile(m_mapping, FILE_MAP_ALL_ACCESS, 0, 0, 0); //get the share position
        T *temp = (T*)pBuffer; //convert data into templet type
        *(temp+ID) = input; //write data into memory
    }

    //这个函数用于从共享内存中读取数据
    void readDataFromMemory(T *output, int ID, int length)
    {
        if (length < 1) return;
        memset(output, 0, length*sizeof(T));
        if (!m_bCreate) return; //no share memory exists
        if (ID < 0 || ID+length > m_maxSize) return;
        pBuffer = MapViewOfFile(m_mapping, FILE_MAP_ALL_ACCESS, 0, 0, 0); //get the share position
        T *temp = (T*)pBuffer; //convert data into templet type
        for (int i = 0; i < length; ++i)
            *(output+i) = *(temp+ID+i); //read data from memory
    }

    //这个函数用于从共享内存中读取数据。一个重载函数是'T readDataFromMemory(int ID)'，它具有相同的功能。
    void readDataFromMemory(T *output, int ID)
    {
        *output = 0;
        if (!m_bCreate) return; //no share memory exists
        if (ID < 0 || ID > m_maxSize-1) return;
        pBuffer = MapViewOfFile(m_mapping, FILE_MAP_ALL_ACCESS, 0, 0, 0); //get the share position
        T *temp = (T*)pBuffer; //convert data into templet type
        *output = *(temp+ID); //read data from memory
    }

    //这个函数用于从共享内存中读取数据。一个重载函数是'void readDataFromMemory(T *output, int ID)'，它具有相同的功能。
    T readDataFromMemory(int ID)
    {
        T data(0);
        if (!m_bCreate) return 0; //no share memory exists
        if (ID < 0 || ID > m_maxSize-1) return 0;
        pBuffer = MapViewOfFile(m_mapping, FILE_MAP_ALL_ACCESS, 0, 0, 0); //get the share position
        T *temp = (T*)pBuffer; //convert data into templet type
        data = *(temp+ID); //read data from memory
        return data;
    }

    bool isMemorySpaceCreated()
    {
        return m_bCreate;
    }

private:
    int m_maxSize;
    bool m_bCreate;
    LPVOID pBuffer;
    HANDLE m_mapping;
    std::string m_name;

};

#endif // SHAREMEM
