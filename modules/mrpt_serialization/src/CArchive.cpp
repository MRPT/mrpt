/*                    _
                     | |    Mobile Robot Programming Toolkit (MRPT)
 _ __ ___  _ __ _ __ | |_
| '_ ` _ \| '__| '_ \| __|          https://www.mrpt.org/
| | | | | | |  | |_) | |_
|_| |_| |_|_|  | .__/ \__|     https://github.com/MRPT/mrpt/
               | |
               |_|

 Copyright (c) 2005-2026, Individual contributors, see AUTHORS file
 See: https://www.mrpt.org/Authors - All rights reserved.
 SPDX-License-Identifier: BSD-3-Clause
*/

#include <mrpt/core/byte_manip.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/serialization/CArchive.h>
#include <mrpt/serialization/CMessage.h>
#include <mrpt/serialization/CSerializable.h>
#include <mrpt/serialization/aligned_serialization.h>

#include <array>
#include <cstring>  // strlen()
#include <iostream>

using namespace mrpt::serialization;

const uint8_t SERIALIZATION_END_FLAG = 0x88;

/** Largest payload describable by sendMessage()'s 16-bit length field. */
constexpr std::size_t MAX_MESSAGE_PAYLOAD_LEN = 0xffff;

size_t CArchive::ReadBuffer(void* Buffer, size_t Count)
{
  ASSERT_(Buffer != nullptr);
  if (Count)
  {
    // Fewer bytes than requested is an error too: otherwise, the rest of the
    // variable being read would be left uninitialized.
    if (Count != this->read(Buffer, Count))
    {
      THROW_EXCEPTION("(EOF?) Cannot read requested number of bytes from stream");
    }
    return Count;
  }
  return 0;
}

/*---------------------------------------------------------------
WriteBuffer
Writes a block of bytes to the stream.
---------------------------------------------------------------*/
void CArchive::WriteBuffer(const void* Buffer, size_t Count)
{
  ASSERT_(Buffer != nullptr);
  if (Count)
  {
    if (Count != this->write(Buffer, Count))
    {
      THROW_EXCEPTION("Cannot write bytes to stream!");
    }
  }
}

CArchive& mrpt::serialization::operator<<(CArchive& out, const mrpt::Clock::time_point& s)
{
  return out.WriteAs<uint64_t>(s.time_since_epoch().count());
}

CArchive& mrpt::serialization::operator>>(CArchive& in, mrpt::Clock::time_point& s)
{
  uint64_t rep;
  in >> rep;
  s = mrpt::Clock::time_point(mrpt::Clock::duration(rep));
  return in;
}

CArchive& mrpt::serialization::operator<<(CArchive& out, const std::vector<bool>& a)
{
  const auto n = static_cast<uint32_t>(a.size());
  out << n;
  if (n)
  {
    std::vector<uint8_t> b(n);
    std::vector<bool>::const_iterator it;
    std::vector<uint8_t>::iterator it2;
    for (it = a.begin(), it2 = b.begin(); it != a.end(); ++it, ++it2)
    {
      *it2 = *it ? 1 : 0;
    }
    out.WriteBuffer(reinterpret_cast<const void*>(b.data()), sizeof(b[0]) * n);
  }
  return out;
}

CArchive& mrpt::serialization::operator<<(CArchive& out, const std::string& str)
{
  const auto n = static_cast<uint32_t>(str.size());
  out << n;
  if (n)
  {
    out.WriteBuffer(str.c_str(), n);
  }
  return out;
}

CArchive& CArchive::operator<<(const std::monostate&)
{
  const char* className = "std::monostate";
  const auto classNamLen = ::strlen(className);
  const int8_t classNamLen_mod = static_cast<int8_t>(classNamLen | 0x80);

  (*this) << classNamLen_mod;
  this->WriteBuffer(className, classNamLen);

  return *this;
}

/*---------------------------------------------------------------
Writes an object to the stream.
---------------------------------------------------------------*/
void CArchive::WriteObject(const CSerializable* o)
{
  MRPT_START

  // First, the "classname".
  const char* className;
  if (o != nullptr)
  {
    className = o->GetRuntimeClass()->className;
  }
  else
  {
    className = "nullptr";
  }

  const auto classNamLen = ::strlen(className);
  const int8_t classNamLen_mod = static_cast<int8_t>(classNamLen | 0x80);

  (*this) << classNamLen_mod;
  this->WriteBuffer(className, classNamLen);

  // Next, the version number:
  if (o != nullptr)
  {
    // Version:
    uint8_t version = o->serializeGetVersion();
    (*this) << version;

    // and object data:
    o->serializeTo(*this);
  }

  // In MRPT 0.5.5 a end flag is introduced:
  (*this) << SERIALIZATION_END_FLAG;

  MRPT_END
}

CArchive& CArchive::operator<<(const CSerializable::Ptr& pObj)
{
  WriteObject(pObj.get());
  return *this;
}

/** Write an object to a stream in the binary MRPT format. */
CArchive& CArchive::operator<<(const CSerializable& obj)
{
  WriteObject(&obj);
  return *this;
}

CArchive& CArchive::operator>>(CSerializable::Ptr& pObj)
{
  pObj = ReadObject();
  return *this;
}

CArchive& CArchive::operator>>(CSerializable& obj)
{
  ReadObject(&obj);
  return *this;
}

namespace mrpt
{
namespace serialization
{
// For backward compatibility, since in MRPT<0.8.1 vector_XXX and
// std::vector<XXX> were exactly equivalent, now there're not.
namespace detail
{
template <typename VEC>
inline CArchive& writeStdVectorToStream(CArchive& s, const VEC& v)
{
  const auto n = static_cast<uint32_t>(v.size());
  s << n;
  if (n)
  {
    s.WriteBufferFixEndianness(&v[0], n);
  }
  return s;
}
template <typename VEC>
inline CArchive& readStdVectorToStream(CArchive& s, VEC& v)
{
  uint32_t n;
  s >> n;
  v.resize(n);
  if (n)
  {
    s.ReadBufferFixEndianness(&v[0], n);
  }
  return s;
}
}  // namespace detail
}  // namespace serialization
}  // namespace mrpt

// Write:
CArchive& mrpt::serialization::operator<<(CArchive& s, const std::vector<float>& a)
{
  return detail::writeStdVectorToStream(s, a);
}
CArchive& mrpt::serialization::operator<<(CArchive& s, const mrpt::aligned_std_vector<float>& a)
{
  return detail::writeStdVectorToStream(s, a);
}
CArchive& mrpt::serialization::operator<<(CArchive& s, const std::vector<double>& a)
{
  return detail::writeStdVectorToStream(s, a);
}
CArchive& mrpt::serialization::operator<<(CArchive& s, const std::vector<int32_t>& a)
{
  return detail::writeStdVectorToStream(s, a);
}
CArchive& mrpt::serialization::operator<<(CArchive& s, const std::vector<uint32_t>& a)
{
  return detail::writeStdVectorToStream(s, a);
}
CArchive& mrpt::serialization::operator<<(CArchive& s, const std::vector<uint16_t>& a)
{
  return detail::writeStdVectorToStream(s, a);
}
CArchive& mrpt::serialization::operator<<(CArchive& s, const std::vector<int16_t>& a)
{
  return detail::writeStdVectorToStream(s, a);
}
CArchive& mrpt::serialization::operator<<(CArchive& s, const std::vector<int64_t>& a)
{
  return detail::writeStdVectorToStream(s, a);
}
CArchive& mrpt::serialization::operator<<(CArchive& s, const std::vector<uint8_t>& a)
{
  return detail::writeStdVectorToStream(s, a);
}
CArchive& mrpt::serialization::operator<<(CArchive& s, const std::vector<int8_t>& a)
{
  return detail::writeStdVectorToStream(s, a);
}

// Read:
CArchive& mrpt::serialization::operator>>(CArchive& s, std::vector<float>& a)
{
  return detail::readStdVectorToStream(s, a);
}
CArchive& mrpt::serialization::operator>>(CArchive& s, mrpt::aligned_std_vector<float>& a)
{
  return detail::readStdVectorToStream(s, a);
}
CArchive& mrpt::serialization::operator>>(CArchive& s, std::vector<double>& a)
{
  return detail::readStdVectorToStream(s, a);
}
CArchive& mrpt::serialization::operator>>(CArchive& s, std::vector<int32_t>& a)
{
  return detail::readStdVectorToStream(s, a);
}
CArchive& mrpt::serialization::operator>>(CArchive& s, std::vector<uint32_t>& a)
{
  return detail::readStdVectorToStream(s, a);
}
CArchive& mrpt::serialization::operator>>(CArchive& s, std::vector<uint16_t>& a)
{
  return detail::readStdVectorToStream(s, a);
}
CArchive& mrpt::serialization::operator>>(CArchive& s, std::vector<int16_t>& a)
{
  return detail::readStdVectorToStream(s, a);
}
CArchive& mrpt::serialization::operator>>(CArchive& s, std::vector<int64_t>& a)
{
  return detail::readStdVectorToStream(s, a);
}
CArchive& mrpt::serialization::operator>>(CArchive& s, std::vector<uint8_t>& a)
{
  return detail::readStdVectorToStream(s, a);
}
CArchive& mrpt::serialization::operator>>(CArchive& s, std::vector<int8_t>& a)
{
  return detail::readStdVectorToStream(s, a);
}

#if MRPT_WORD_SIZE != 32  // If it's 32 bit, size_t <=> uint32_t
CArchive& mrpt::serialization::operator<<(CArchive& s, const std::vector<size_t>& a)
{
  return detail::writeStdVectorToStream(s, a);
}
CArchive& mrpt::serialization::operator>>(CArchive& s, std::vector<size_t>& a)
{
  return detail::readStdVectorToStream(s, a);
}
#endif

CArchive& mrpt::serialization::operator>>(CArchive& in, std::vector<bool>& a)
{
  uint32_t n;
  in >> n;
  a.resize(n);
  if (n)
  {
    std::vector<uint8_t> b(n);
    in.ReadBuffer(b.data(), sizeof(b[0]) * n);
    std::vector<uint8_t>::iterator it2;
    std::vector<bool>::iterator it;
    for (it = a.begin(), it2 = b.begin(); it != a.end(); ++it, ++it2)
    {
      *it = (*it2 != 0);
    }
  }
  return in;
}

CArchive& mrpt::serialization::operator>>(CArchive& in, std::string& str)
{
  uint32_t n;
  in >> n;
  str.resize(n);
  if (n)
  {
    in.ReadBuffer(str.data(), n);
  }
  return in;
}

void CArchive::internal_ReadObjectHeader(
    std::string& strClassName,
    bool& isOldFormat,  // NOLINT(bugprone-easily-swappable-parameters)
    uint8_t& version)
{
  uint8_t lengthReadClassName = 0;
  char readClassName[260] = {};

  // First, the length of the class name. Only reading nothing here is the end
  // of the stream: errors of the stream itself propagate as they are.
  if (sizeof(lengthReadClassName) != read(&lengthReadClassName, sizeof(lengthReadClassName)))
  {
    THROW_TYPED_EXCEPTION_FMT(
        CExceptionEOF, "Cannot read object due to EOF in %s", getArchiveDescription().c_str());
  }

  try
  {
    // Is in old format (< MRPT 0.5.5)?
    if (!(lengthReadClassName & 0x80))
    {
      isOldFormat = true;
      uint8_t buf[3];
      if (3 != ReadBuffer(buf, 3))
      {
        THROW_EXCEPTION("Cannot read object header from stream! (EOF?)");
      }
      if (buf[0] || buf[1] || buf[2])
      {
        THROW_EXCEPTION(
            "Expecting 0x00 00 00 while parsing old streaming header "
            "(Perhaps it's a gz-compressed stream? Use a GZ-stream for "
            "reading)");
      }
    }
    else
    {
      isOldFormat = false;
    }

    // Remove MSB:
    lengthReadClassName &= 0x7F;

    // Sensible class name size?
    if (lengthReadClassName > 120)
    {
      THROW_EXCEPTION(
          "Class name has more than 120 chars. This probably means a corrupted binary stream.");
    }

    if (lengthReadClassName != ReadBuffer(readClassName, lengthReadClassName))
    {
      THROW_EXCEPTION("Cannot read object class name from stream!");
    }

    readClassName[lengthReadClassName] = '\0';

    // Pass to string class:
    strClassName = readClassName;

    // Next, the version number:
    if (isOldFormat)
    {
      int32_t version_old;
      // Handle big endian right:
      if (sizeof(version_old) != ReadBufferFixEndianness(&version_old, 1 /*element count*/))
      {
        THROW_EXCEPTION("Cannot read object streaming version from stream!");
      }
      ASSERT_(version_old >= 0 && version_old < 255);
      version = static_cast<uint8_t>(version_old);
    }
    else if (
        // Neither of these two carries a version byte, see WriteObject() and
        // operator<<(const std::monostate&):
        strClassName != "nullptr" && strClassName != "std::monostate" &&
        sizeof(version) != ReadBuffer(reinterpret_cast<void*>(&version), sizeof(version)))
    {
      THROW_EXCEPTION("Cannot read object streaming version from stream!");
    }
  }
  catch (const std::bad_alloc&)
  {
    throw;
  }
  catch (const std::exception& e)
  {
    THROW_EXCEPTION_FMT(
        "Exception while parsing typed object '%s' from %s.\nOriginal exception:\n%s",
        readClassName, getArchiveDescription().c_str(), e.what());
  }
}  // end method

void CArchive::internal_ReadObject(
    CSerializable* obj, const std::string& strClassName, bool isOldFormat, uint8_t version)
{
  try
  {
    if (obj)
    {
      // Not de-serializing an "nullptr":
      obj->serializeFrom(*this, version);
    }
    if (!isOldFormat)
    {
      uint8_t endFlag;
      if (sizeof(endFlag) != ReadBuffer(reinterpret_cast<void*>(&endFlag), sizeof(endFlag)))
      {
        THROW_EXCEPTION_FMT(
            "Cannot read object streaming version from %s", getArchiveDescription().c_str());
      }
      if (endFlag != SERIALIZATION_END_FLAG)
      {
        THROW_EXCEPTION_FMT(
            "end-flag missing: There is a bug in the deserialization method of class: '%s'",
            strClassName.c_str());
      }
    }
  }
  catch (const std::bad_alloc&)
  {
    throw;
  }
  catch (const CExceptionEOF&)
  {
    throw;
  }
  catch (const std::exception& e)
  {
    THROW_EXCEPTION_FMT(
        "Exception while parsing typed object '%s' from "
        "%s\nOriginal exception:\n%s",
        strClassName.c_str(), getArchiveDescription().c_str(), e.what());
  }
}

/*---------------------------------------------------------------
Reads an object from stream, where its class is determined
by an existing object
exception std::exception On I/O error or undefined class.
---------------------------------------------------------------*/
void CArchive::ReadObject(CSerializable* existingObj)
{
  using mrpt::rtti::TRuntimeClassId;

  std::string strClassName;
  bool isOldFormat{false};
  uint8_t version = 0xff;

  internal_ReadObjectHeader(strClassName, isOldFormat, version);

  ASSERT_(existingObj && strClassName != "nullptr");
  ASSERT_(strClassName != "nullptr");

  const TRuntimeClassId* id = existingObj->GetRuntimeClass();
  const TRuntimeClassId* id2 = mrpt::rtti::findRegisteredClass(strClassName);

  if (!id2)
  {
    THROW_EXCEPTION_FMT(
        "Stored object has class '%s' which is not registered!", strClassName.c_str());
  }
  if (id != id2)
  {
    THROW_EXCEPTION(mrpt::format(
        "Stored class does not match with existing object!!:\n Stored: %s\n Expected: %s",
        id2->className, id->className));
  }

  internal_ReadObject(existingObj, strClassName, isOldFormat, version);
}

CArchive& mrpt::serialization::operator<<(CArchive& s, const std::vector<std::string>& vec)
{
  auto N = static_cast<uint32_t>(vec.size());
  s << N;
  for (size_t i = 0; i < N; i++)
  {
    s << vec[i];
  }
  return s;
}

CArchive& mrpt::serialization::operator>>(CArchive& s, std::vector<std::string>& vec)
{
  uint32_t N;
  s >> N;
  vec.resize(N);
  for (size_t i = 0; i < N; i++)
  {
    s >> vec[i];
  }
  return s;
}

void CArchive::sendMessage(const CMessage& msg)
{
  MRPT_START

  // The frame's length field is 16 bits wide, so anything longer cannot be
  // described by the format at all: without this check the length would
  // silently wrap around and, past ~64 KiB, the payload copy below would run
  // past the end of the frame buffer.
  ASSERTMSG_(
      msg.content.size() <= MAX_MESSAGE_PAYLOAD_LEN,
      mrpt::format(
          "Message payload is too long (%zu bytes) for the frame format (max: %u bytes)",
          msg.content.size(), static_cast<unsigned int>(MAX_MESSAGE_PAYLOAD_LEN)));

  std::array<uint8_t, 0x10100> buf{};
  std::size_t nBytesTx = 0;

  const bool msg_format_is_tiny = msg.content.size() < 256;

  // Build frame -------------------------------------
  buf[nBytesTx++] = msg_format_is_tiny ? 0x69 : 0x79;
  buf[nBytesTx++] = static_cast<uint8_t>(msg.type);

  if (msg_format_is_tiny)
  {
    buf[nBytesTx++] = static_cast<uint8_t>(msg.content.size());
  }
  else
  {
    // Note the order: the frame carries the high byte first, as documented
    // in sendMessage() and as expected by receiveMessage():
    buf[nBytesTx++] = (msg.content.size() >> 8) & 0xff;  // hi
    buf[nBytesTx++] = msg.content.size() & 0xff;         // lo
  }

  if (!msg.content.empty())
  {
    std::memcpy(&buf.at(nBytesTx), msg.content.data(), msg.content.size());
  }
  nBytesTx += msg.content.size();
  buf[nBytesTx++] = 0x96;

  // Send buffer -------------------------------------
  WriteBuffer(buf.data(), nBytesTx);  // Exceptions will be raised on errors here

  MRPT_END
}

bool CArchive::receiveMessage(CMessage& msg)
{
  MRPT_START
  std::vector<unsigned char> buf(66000);
  std::size_t nBytesInFrame = 0;
  std::size_t nBytesToRx = 0;
  uint8_t tries = 2;
  std::size_t payload_len = 0;
  std::size_t expectedLen = 0;

  for (;;)
  {
    if (nBytesInFrame < 4)
    {
      nBytesToRx = 1;
    }
    else
    {
      if (buf[0] == 0x69)
      {
        payload_len = buf[2];
        expectedLen = payload_len + 4;
      }
      else if (buf[0] == 0x79)
      {
        payload_len = static_cast<size_t>(MAKEWORD16B(buf[3] /*low*/, buf[2] /*hi*/));  // Length
        expectedLen = payload_len + 5u;
      }
      nBytesToRx = expectedLen - nBytesInFrame;
    }  // end else

    // Read the missing bytes, if any. Note that a frame with an empty payload
    // is already complete at this point, and reading zero bytes would be
    // mistaken for an end-of-stream condition below:
    if (nBytesToRx != 0)
    {
      unsigned long nBytesRx = 0;
      try
      {
        // Not ReadBuffer(), since a frame may arrive in several parts:
        nBytesRx = read(&buf[nBytesInFrame], nBytesToRx);
      }
      catch (const std::exception& e)
      {
        std::cerr << "Error reading from stream: " << e.what() << "\n";
      }

      // No more data! (read timeout is already included in the call to
      // "Read")
      if (!nBytesRx)
      {
        return false;
      }

      if (!nBytesInFrame && buf[0] != 0x69 && buf[0] != 0x79)
      {
        // Start flag is invalid: drop the byte and re-sync, up to a few times.
        if (!tries--)
        {
          return false;
        }
        continue;
      }

      // Is a new byte for the frame:
      nBytesInFrame += nBytesRx;
    }

    if (expectedLen != 0 && nBytesInFrame == expectedLen)
    {
      // Frame complete
      // check for frame be ok:

      // End flag?
      if (buf[nBytesInFrame - 1] != 0x96)
      {
        // Error in frame!
        return false;
      }

      // copy out data:
      msg.type = buf[1];
      msg.content.resize(payload_len);
      if (!msg.content.empty())
      {
        // The payload starts right after the header, whose size depends on
        // whether the "tiny" (1-byte length) format is in use:
        const std::size_t payloadOffset = (buf[0] == 0x69) ? 3 : 4;
        std::memcpy(msg.content.data(), &buf[payloadOffset], payload_len);
      }
      return true;
    }
  }
  MRPT_END
}
