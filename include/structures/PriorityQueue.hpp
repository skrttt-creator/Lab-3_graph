#pragma once

#include <cstddef>
#include <functional>
#include <utility>
#include "../core/DynamicArray.hpp"
#include "../core/Exceptions.hpp"
#include "../core/Sequence.hpp"
#include "../core/UnqPtr.hpp"

template <typename T, typename K = double, typename Compare = std::less<K>>
class PriorityQueue : public Sequence<T> {
private:
    struct Entry {
        T item;
        K priority;

        Entry() : item{}, priority{} {}
        Entry(T val, K prio) : item(std::move(val)), priority(std::move(prio)) {}
    };

    DynamicArray<Entry> heap;
    size_t count;
    Compare comp;

    bool hasHigherPriority(const Entry& a, const Entry& b) const {
        return comp(a.priority, b.priority);
    }

    void siftUp(size_t idx) {
        while (idx > 0) {
            size_t parent = (idx - 1) / 2;
            if (hasHigherPriority(heap[idx], heap[parent])) {
                std::swap(heap[idx], heap[parent]);
                idx = parent;
            } else {
                break;
            }
        }
    }

    void siftDown(size_t idx) {
        while (true) {
            size_t left = 2 * idx + 1;
            size_t right = 2 * idx + 2;
            size_t best = idx;

            if (left < count && hasHigherPriority(heap[left], heap[best])) {
                best = left;
            }
            if (right < count && hasHigherPriority(heap[right], heap[best])) {
                best = right;
            }
            if (best != idx) {
                std::swap(heap[idx], heap[best]);
                idx = best;
            } else {
                break;
            }
        }
    }

    // скрытые методы Sequence
    T Get(int index) const override {
        if (index < 0 || static_cast<size_t>(index) >= count) {
            throw IndexOutOfRangeException("PriorityQueue::Get index out of range");
        }
        return heap[static_cast<size_t>(index)].item;
    }

    T GetFirst() const override {
        if (count == 0) {
            throw EmptyCollectionException("PriorityQueue::GetFirst on empty queue");
        }
        return heap[0].item;
    }

    T GetLast() const override {
        if (count == 0) {
            throw EmptyCollectionException("PriorityQueue::GetLast on empty queue");
        }
        return heap[count - 1].item;
    }

    UnqPtr<Sequence<T>> GetSubsequence(int startIndex, int endIndex) const override {
        if (startIndex < 0 || endIndex < startIndex || static_cast<size_t>(endIndex) >= count) {
            throw IndexOutOfRangeException("PriorityQueue::GetSubsequence invalid range");
        }
        auto sub = makeUnq<ArraySequence<T>>(static_cast<size_t>(endIndex - startIndex + 1));
        for (int i = startIndex; i <= endIndex; ++i) {
            sub->Append(heap[static_cast<size_t>(i)].item);
        }
        return sub;
    }

    void Append(T item) override {
        Enqueue(std::move(item), K{});
    }

    void Prepend(T item) override {
        Enqueue(std::move(item), K{});
    }

    void InsertAt(int, T) override {
        throw InvalidOperationException("invalid operation");
    }

    void Remove(T) override {
        throw InvalidOperationException("invalid operation");
    }

public:
    explicit PriorityQueue(Compare comparator = Compare{})
        : heap(), count(0), comp(std::move(comparator)) {}

    T Peek(const int i) const {
        return Get(i);
    }

    T PeekFirst() const {
        return GetFirst();
    }

    T PeekLast() const {
        return GetLast();
    }

    const K& PeekFirstPriority() const {
        if (count == 0) {
            throw EmptyCollectionException("PriorityQueue::PeekFirstPriority on empty queue");
        }
        return heap[0].priority;
    }

    void Enqueue(T item, K priority) {
        Entry entry(std::move(item), std::move(priority));
        if (count < heap.size()) {
            heap[count] = std::move(entry);
        } else {
            heap.pushBack(std::move(entry));
        }
        siftUp(count);
        ++count;
    }

    T Dequeue() {
        if (count == 0) {
            throw EmptyCollectionException("PriorityQueue::Dequeue on empty queue");
        }
        T result = std::move(heap[0].item);
        --count;
        if (count > 0) {
            heap[0] = std::move(heap[count]);
            siftDown(0);
        }
        return result;
    }

    int GetLength() const override {
        return static_cast<int>(count);
    }

    size_t size() const noexcept {
        return count;
    }

    bool empty() const noexcept {
        return count == 0;
    }

    void clear() {
        heap.clear();
        count = 0;
    }
};
